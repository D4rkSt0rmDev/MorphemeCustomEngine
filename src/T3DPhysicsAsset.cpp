#include "T3DPhysicsAsset.h"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace CustomEngine
{

namespace
{

// Finds "key" at/after `from` and returns the value of a balanced-parenthesis block
// immediately following it ("key=(...)"), i.e. everything between the "(" right after key and
// its matching ")". outEnd is set to just past the closing paren (std::string::npos on failure).
std::string ExtractParenBlock(const std::string& text, const std::string& key, size_t from, size_t& outEnd)
{
  const size_t keyPos = text.find(key, from);
  if (keyPos == std::string::npos) { outEnd = std::string::npos; return {}; }
  const size_t openPos = keyPos + key.size();
  if (openPos >= text.size() || text[openPos] != '(') { outEnd = std::string::npos; return {}; }
  int depth = 0;
  for (size_t i = openPos; i < text.size(); ++i)
  {
    if (text[i] == '(') ++depth;
    else if (text[i] == ')')
    {
      --depth;
      if (depth == 0)
      {
        outEnd = i + 1;
        return text.substr(openPos + 1, i - openPos - 1);
      }
    }
  }
  outEnd = std::string::npos;
  return {};
}

bool FindFloat(const std::string& text, const std::string& key, size_t from, float& outValue)
{
  const size_t keyPos = text.find(key, from);
  if (keyPos == std::string::npos)
    return false;
  outValue = (float)std::atof(text.c_str() + keyPos + key.size());
  return true;
}

bool FindQuotedString(const std::string& text, const std::string& key, size_t from, std::string& outValue)
{
  const size_t keyPos = text.find(key, from);
  if (keyPos == std::string::npos)
    return false;
  const size_t q0 = text.find('"', keyPos + key.size());
  if (q0 == std::string::npos)
    return false;
  const size_t q1 = text.find('"', q0 + 1);
  if (q1 == std::string::npos)
    return false;
  outValue = text.substr(q0 + 1, q1 - q0 - 1);
  return true;
}

// Parses a "(X=...,Y=...,Z=...)" block's components.
void ParseVec3(const std::string& block, float out[3])
{
  FindFloat(block, "X=", 0, out[0]);
  FindFloat(block, "Y=", 0, out[1]);
  FindFloat(block, "Z=", 0, out[2]);
}

// Finds "key=(X=...,Y=...,Z=...)" at/after `from` and parses the vector.
bool FindVec3(const std::string& text, const std::string& key, size_t from, float out[3])
{
  size_t end;
  const std::string block = ExtractParenBlock(text, key, from, end);
  if (block.empty() && end == std::string::npos)
    return false;
  ParseVec3(block, out);
  return true;
}

// Volume of the closed triangle mesh in a ConvexElem's "VertexData=((X=..),(X=..),..)" +
// "IndexData=(i0,i1,i2,...)", by the divergence theorem (sum of signed tetrahedron volumes about
// the origin). Returns 0 if either list is missing/degenerate. `scale` is the element
// FTransform's Scale3D (volume scales with |sx*sy*sz|; translation cannot change a volume).
float ParseConvexVolume(const std::string& block, size_t from, const float scale[3])
{
  size_t vertsEnd, idxEnd;
  const std::string verts = ExtractParenBlock(block, "VertexData=", from, vertsEnd);
  const std::string idx = ExtractParenBlock(block, "IndexData=", from, idxEnd);
  if (verts.empty() || idx.empty())
    return 0.0f;

  std::vector<float> vp;
  for (size_t pos = 0; pos < verts.size(); )
  {
    // Each vertex is a flat "(X=..,Y=..,Z=..)" group - no nesting to balance here.
    const size_t open = verts.find('(', pos);
    if (open == std::string::npos)
      break;
    const size_t close = verts.find(')', open);
    if (close == std::string::npos)
      break;
    float xyz[3] = { 0.0f, 0.0f, 0.0f };
    ParseVec3(verts.substr(open + 1, close - open - 1), xyz);
    vp.push_back(xyz[0]);
    vp.push_back(xyz[1]);
    vp.push_back(xyz[2]);
    pos = close + 1;
  }
  if (vp.size() < 12)
    return 0.0f;

  std::vector<int> tri;
  for (const char* p = idx.c_str(); *p; )
  {
    tri.push_back(std::atoi(p));
    const char* comma = std::strchr(p, ',');
    p = comma ? comma + 1 : p + std::strlen(p);
  }
  if (tri.size() < 3)
    return 0.0f;

  const size_t numVerts = vp.size() / 3;
  double sixVolume = 0.0;
  for (size_t t = 0; t + 2 < tri.size(); t += 3)
  {
    const size_t a = (size_t)tri[t], b = (size_t)tri[t + 1], c = (size_t)tri[t + 2];
    if (a >= numVerts || b >= numVerts || c >= numVerts)
      return 0.0f; // malformed index list - don't trust the result
    const float* va = &vp[a * 3];
    const float* vb = &vp[b * 3];
    const float* vc = &vp[c * 3];
    // va . (vb x vc)
    sixVolume += (double)va[0] * ((double)vb[1] * vc[2] - (double)vb[2] * vc[1])
               + (double)va[1] * ((double)vb[2] * vc[0] - (double)vb[0] * vc[2])
               + (double)va[2] * ((double)vb[0] * vc[1] - (double)vb[1] * vc[0]);
  }
  const double scaleFactor =
    std::fabs((double)scale[0] * (double)scale[1] * (double)scale[2]);
  return (float)(std::fabs(sixVolume) / 6.0 * scaleFactor);
}

// All "beginMarker ... End Object" spans (non-nested - true for SkeletalBodySetup and
// PhysicsConstraintTemplate object bodies in this file format).
std::vector<std::string> FindBlocks(const std::string& text, const std::string& beginMarker)
{
  std::vector<std::string> blocks;
  size_t pos = 0;
  for (;;)
  {
    const size_t b = text.find(beginMarker, pos);
    if (b == std::string::npos)
      break;
    const size_t e = text.find("End Object", b);
    if (e == std::string::npos)
      break;
    blocks.push_back(text.substr(b, e - b));
    pos = e + 10; // past "End Object"
  }
  return blocks;
}

T3DBodyShape ParseShape(const std::string& block, std::vector<T3DBodyShape>& outExtraShapes)
{
  T3DBodyShape shape;

  const size_t sphylPos = block.find("SphylElems=(");
  const size_t boxPos = block.find("BoxElems=(");
  const size_t convexPos = block.find("ConvexElems=(");

  if (sphylPos != std::string::npos)
  {
    // The first Sphyl element is the part's primary shape; any additional ones go to
    // outExtraShapes (e.g. spine_03's upper-chest capsule - RigPhysXDef::PartDef attaches
    // them to the same actor, see RigPhysX::build).
    shape.type = T3DBodyShape::kCapsule;
    FindFloat(block, "Radius=", sphylPos, shape.radiusCm);
    float length = 0.0f;
    FindFloat(block, "Length=", sphylPos, length);
    shape.halfLengthCm = length * 0.5f;
    // Center/Rotation omitted by the exporter mean zero/identity - valid placement data.
    shape.hasTransform = true;
    FindVec3(block, "Center=", sphylPos, shape.centerCm);
    size_t rotEnd;
    const std::string rot = ExtractParenBlock(block, "Rotation=", sphylPos, rotEnd);
    if (!rot.empty())
    {
      FindFloat(rot, "Pitch=", 0, shape.rotPitchDeg);
      FindFloat(rot, "Yaw=", 0, shape.rotYawDeg);
      FindFloat(rot, "Roll=", 0, shape.rotRollDeg);
    }

    // Additional Sphyl elements of the same body, if any.
    size_t sphylListEnd;
    const std::string sphylList = ExtractParenBlock(block, "SphylElems=", sphylPos, sphylListEnd);
    if (!sphylList.empty())
    {
      const size_t firstCenter = sphylList.find("Center=(");
      size_t elemPos = (firstCenter != std::string::npos)
        ? sphylList.find("Center=(", firstCenter + 1) : std::string::npos;
      while (elemPos != std::string::npos)
      {
        const size_t nextCenter = sphylList.find("Center=(", elemPos + 1);
        const std::string win = sphylList.substr(elemPos,
          (nextCenter != std::string::npos ? nextCenter : sphylList.size()) - elemPos);
        T3DBodyShape extra;
        extra.type = T3DBodyShape::kCapsule;
        extra.hasTransform = true;
        FindVec3(win, "Center=", 0, extra.centerCm);
        size_t extraRotEnd;
        const std::string extraRot = ExtractParenBlock(win, "Rotation=", 0, extraRotEnd);
        if (!extraRot.empty())
        {
          FindFloat(extraRot, "Pitch=", 0, extra.rotPitchDeg);
          FindFloat(extraRot, "Yaw=", 0, extra.rotYawDeg);
          FindFloat(extraRot, "Roll=", 0, extra.rotRollDeg);
        }
        FindFloat(win, "Radius=", 0, extra.radiusCm);
        float extraLength = 0.0f;
        FindFloat(win, "Length=", 0, extraLength);
        extra.halfLengthCm = extraLength * 0.5f;
        outExtraShapes.push_back(extra);
        elemPos = nextCenter;
      }
    }
  }
  else if (boxPos != std::string::npos)
  {
    shape.type = T3DBodyShape::kBox;
    shape.hasTransform = true;
    FindVec3(block, "Center=", boxPos, shape.centerCm);
    // Skip past Center=(...) and Rotation=(...) (parsed above) so the X=/Y=/Z= found next are
    // the box's own dimensions, not components of those sub-blocks.
    size_t afterRotation;
    const std::string rot = ExtractParenBlock(block, "Rotation=", boxPos, afterRotation);
    if (!rot.empty())
    {
      FindFloat(rot, "Pitch=", 0, shape.rotPitchDeg);
      FindFloat(rot, "Yaw=", 0, shape.rotYawDeg);
      FindFloat(rot, "Roll=", 0, shape.rotRollDeg);
    }
    const size_t searchFrom = (afterRotation != std::string::npos) ? afterRotation : boxPos;
    float x = 0.0f, y = 0.0f, z = 0.0f;
    FindFloat(block, "X=", searchFrom, x);
    FindFloat(block, "Y=", searchFrom, y);
    FindFloat(block, "Z=", searchFrom, z);
    // T3D's FKBoxElem X/Y/Z are full box dimensions, not half-extents.
    shape.halfExtentsCm[0] = x * 0.5f;
    shape.halfExtentsCm[1] = y * 0.5f;
    shape.halfExtentsCm[2] = z * 0.5f;
  }
  else if (convexPos != std::string::npos)
  {
    // No convex hull support (RigPhysXDef only has box/capsule/sphere) - approximate with the
    // convex hull's own AABB (ElemBox), which ufbx-adjacent PhysX shapes call ElemBox here too.
    shape.type = T3DBodyShape::kBoundingBoxApprox;
    size_t elemBoxEnd;
    const std::string elemBox = ExtractParenBlock(block, "ElemBox=", convexPos, elemBoxEnd);
    size_t minEnd, maxEnd;
    const std::string minBlock = ExtractParenBlock(elemBox, "Min=", 0, minEnd);
    const std::string maxBlock = ExtractParenBlock(elemBox, "Max=", 0, maxEnd);
    float minV[3] = { 0, 0, 0 }, maxV[3] = { 0, 0, 0 };
    ParseVec3(minBlock, minV);
    ParseVec3(maxBlock, maxV);

    // ElemBox is the AABB of the element's *raw* VertexData, i.e. in the convex element's own
    // space - the element's FTransform (Scale3D + Translation) still has to be applied to get
    // bone space. Ignoring it shrank the AnimMan feet by the authored Y scale (1.2249 -> 5.6cm
    // of missing toe: 24.6cm instead of 30.1cm long) and left the box centred 3.9cm too far
    // back, which shortens the balance support polygon and the toe-off lever exactly where the
    // stepping behaviours need them. Rotation is parsed too so a rotated hull is not silently
    // mis-sized; when it is not identity the AABB is only an approximation either way.
    size_t xfEnd;
    const std::string xf = ExtractParenBlock(block, "Transform=", convexPos, xfEnd);
    float scale[3] = { 1.0f, 1.0f, 1.0f };
    if (!xf.empty())
    {
      float translation[3] = { 0.0f, 0.0f, 0.0f };
      FindVec3(xf, "Scale3D=", 0, scale);
      FindVec3(xf, "Translation=", 0, translation);
      for (int c = 0; c < 3; ++c)
      {
        float lo = minV[c] * scale[c] + translation[c];
        float hi = maxV[c] * scale[c] + translation[c];
        if (lo > hi) { const float t = lo; lo = hi; hi = t; } // negative scale flips the bounds
        minV[c] = lo;
        maxV[c] = hi;
      }
    }

    shape.hullVolumeCm3 = ParseConvexVolume(block, convexPos, scale);

    shape.halfExtentsCm[0] = (maxV[0] - minV[0]) * 0.5f;
    shape.halfExtentsCm[1] = (maxV[1] - minV[1]) * 0.5f;
    shape.halfExtentsCm[2] = (maxV[2] - minV[2]) * 0.5f;
    // The AABB center is real placement data (bone-local, UE cm) - use it for the approx box.
    shape.centerCm[0] = (maxV[0] + minV[0]) * 0.5f;
    shape.centerCm[1] = (maxV[1] + minV[1]) * 0.5f;
    shape.centerCm[2] = (maxV[2] + minV[2]) * 0.5f;
    shape.hasTransform = true;
  }

  return shape;
}

bool ParseBodyBlock(const std::string& block, T3DBody& outBody)
{
  if (!FindQuotedString(block, "BoneName=", 0, outBody.boneName))
    return false;
  outBody.shape = ParseShape(block, outBody.extraShapes);
  FindFloat(block, "MassInKgOverride=", 0, outBody.massKgOverride);
  // Per-body instance properties (damping, CCD) live in the body's own DefaultInstance block.
  size_t instEnd;
  const std::string inst = ExtractParenBlock(block, "DefaultInstance=", 0, instEnd);
  if (!inst.empty())
  {
    float v = 0.0f;
    if (FindFloat(inst, "LinearDamping=", 0, v))
      outBody.linearDamping = v;
    if (FindFloat(inst, "AngularDamping=", 0, v))
      outBody.angularDamping = v;
    outBody.useCCD = inst.find("bUseCCD=True") != std::string::npos;
    outBody.overrideMass = inst.find("bOverrideMass=True") != std::string::npos;
  }
  return true;
}

bool ParseConstraintBlock(const std::string& block, T3DConstraint& outC)
{
  std::string jointName, bone1;
  const bool hasJointName = FindQuotedString(block, "JointName=", 0, jointName);
  const bool hasBone1 = FindQuotedString(block, "ConstraintBone1=", 0, bone1);
  if (!hasJointName && !hasBone1)
    return false;
  outC.childBone = hasBone1 ? bone1 : jointName;
  FindQuotedString(block, "ConstraintBone2=", 0, outC.parentBone);
  // Joint anchors (omitted by the exporter when zero - the fields already default to 0).
  FindVec3(block, "Pos1=", 0, outC.pos1Cm);
  FindVec3(block, "Pos2=", 0, outC.pos2Cm);
  // Child-side constraint frame (omitted when it matches the bone frame - the fields already
  // default to the identity basis).
  FindVec3(block, "PriAxis1=", 0, outC.priAxis1);
  FindVec3(block, "SecAxis1=", 0, outC.secAxis1);

  size_t profileEnd;
  const std::string profile = ExtractParenBlock(block, "ProfileInstance=", 0, profileEnd);

  size_t coneEnd;
  const std::string cone = ExtractParenBlock(profile, "ConeLimit=", 0, coneEnd);
  if (!cone.empty())
  {
    FindFloat(cone, "Swing1LimitDegrees=", 0, outC.swing1LimitDeg);
    FindFloat(cone, "Swing2LimitDegrees=", 0, outC.swing2LimitDeg);
    outC.swing1Locked = cone.find("Swing1Motion=ACM_Limited") == std::string::npos
      && cone.find("Swing1Motion=ACM_Free") == std::string::npos;
    outC.swing2Locked = cone.find("Swing2Motion=ACM_Limited") == std::string::npos
      && cone.find("Swing2Motion=ACM_Free") == std::string::npos;
  }

  size_t twistEnd;
  const std::string twist = ExtractParenBlock(profile, "TwistLimit=", 0, twistEnd);
  if (!twist.empty())
  {
    FindFloat(twist, "TwistLimitDegrees=", 0, outC.twistLimitDeg);
    outC.twistLocked = twist.find("TwistMotion=ACM_Limited") == std::string::npos
      && twist.find("TwistMotion=ACM_Free") == std::string::npos;
    // TwistLimitDegrees is omitted by the exporter when it's still at UE's default even though
    // TwistMotion=ACM_Limited (seen on upperarm_l/r and head in a real export) - fall back to a
    // reasonable anatomical default rather than leaving the twist range at 0.
    if (!outC.twistLocked && outC.twistLimitDeg <= 0.0f)
      outC.twistLimitDeg = 45.0f;
  }

  return true;
}

} // namespace

//----------------------------------------------------------------------------------------------------------------------
const T3DBody* T3DPhysicsAsset::findBody(const std::string& boneName) const
{
  for (const T3DBody& b : bodies)
  {
    if (b.boneName == boneName)
      return &b;
  }
  return nullptr;
}

//----------------------------------------------------------------------------------------------------------------------
const T3DConstraint* T3DPhysicsAsset::findConstraint(const std::string& childBone) const
{
  for (const T3DConstraint& c : constraints)
  {
    if (c.childBone == childBone)
      return &c;
  }
  return nullptr;
}

//----------------------------------------------------------------------------------------------------------------------
bool ImportT3DPhysicsAsset(const char* path, T3DPhysicsAsset& outAsset, std::string& outError)
{
  outAsset.bodies.clear();
  outAsset.constraints.clear();
  outError.clear();

  std::ifstream file(path, std::ios::binary);
  if (!file)
  {
    outError = "could not open file";
    return false;
  }
  std::ostringstream ss;
  ss << file.rdbuf();
  const std::string text = ss.str();

  for (const std::string& block : FindBlocks(text, "Begin Object Name=\"SkeletalBodySetup_"))
  {
    T3DBody body;
    if (ParseBodyBlock(block, body) && body.boneName != "root")
      outAsset.bodies.push_back(std::move(body));
  }

  for (const std::string& block : FindBlocks(text, "Begin Object Name=\"PhysicsConstraintTemplate_"))
  {
    T3DConstraint c;
    if (ParseConstraintBlock(block, c) && c.parentBone != "root")
      outAsset.constraints.push_back(std::move(c));
  }

  if (outAsset.bodies.empty())
  {
    outError = "no SkeletalBodySetup bodies found (unexpected .t3d structure?)";
    return false;
  }

  return true;
}

} // namespace CustomEngine
