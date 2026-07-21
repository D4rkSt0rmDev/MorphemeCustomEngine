#include "T3DPhysicsAsset.h"

#include <cstdlib>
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

T3DBodyShape ParseShape(const std::string& block)
{
  T3DBodyShape shape;

  const size_t sphylPos = block.find("SphylElems=(");
  const size_t boxPos = block.find("BoxElems=(");
  const size_t convexPos = block.find("ConvexElems=(");

  if (sphylPos != std::string::npos)
  {
    // Only the first Sphyl element is used if a body has more than one (e.g. spine_03) -
    // RigPhysXDef (and this rig builder, see AnimManRig.h) only support one shape per part.
    shape.type = T3DBodyShape::kCapsule;
    FindFloat(block, "Radius=", sphylPos, shape.radiusCm);
    float length = 0.0f;
    FindFloat(block, "Length=", sphylPos, length);
    shape.halfLengthCm = length * 0.5f;
  }
  else if (boxPos != std::string::npos)
  {
    shape.type = T3DBodyShape::kBox;
    // Skip past Center=(...) and Rotation=(...) (not used - see T3DPhysicsAsset.h) so the
    // X=/Y=/Z= found next are the box's own dimensions, not components of those sub-blocks.
    size_t afterRotation;
    ExtractParenBlock(block, "Rotation=", boxPos, afterRotation);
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
    float minX = 0, minY = 0, minZ = 0, maxX = 0, maxY = 0, maxZ = 0;
    FindFloat(minBlock, "X=", 0, minX); FindFloat(minBlock, "Y=", 0, minY); FindFloat(minBlock, "Z=", 0, minZ);
    FindFloat(maxBlock, "X=", 0, maxX); FindFloat(maxBlock, "Y=", 0, maxY); FindFloat(maxBlock, "Z=", 0, maxZ);
    shape.halfExtentsCm[0] = (maxX - minX) * 0.5f;
    shape.halfExtentsCm[1] = (maxY - minY) * 0.5f;
    shape.halfExtentsCm[2] = (maxZ - minZ) * 0.5f;
  }

  return shape;
}

bool ParseBodyBlock(const std::string& block, T3DBody& outBody)
{
  if (!FindQuotedString(block, "BoneName=", 0, outBody.boneName))
    return false;
  outBody.shape = ParseShape(block);
  FindFloat(block, "MassInKgOverride=", 0, outBody.massKgOverride);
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
