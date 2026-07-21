#pragma once

// Data that crosses the boundary between the behaviour network and the
// behaviours: control parameters, message/parameter payloads and animation
// guidance. These are plain data views - the arrays are owned by the caller
// (a network node) and only borrowed by the behaviour for the duration of the
// call, so the structs hold raw pointers plus element counts and offer
// bounds-checked per-index accessors.

#include <cstdint>

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
// Control parameters sent from a behaviour node to its behaviour. Replacing the
// old attribute-data blob with flat typed arrays; the meaning of each index is
// agreed between the node and the behaviour (same layout on both sides).
struct BehaviourControlParams
{
  int32_t*  ints       = nullptr;
  uint32_t  numInts    = 0;
  float*    floats     = nullptr;
  uint32_t  numFloats  = 0;
  uint32_t* uints      = nullptr;
  uint32_t  numUInts   = 0;
  bool*     bools      = nullptr;
  uint32_t  numBools   = 0;
  Vector3*  vector3s   = nullptr;
  uint32_t  numVector3s = 0;

  // True on the update in which the owning node started the behaviour.
  bool startedBehaviour = false;

  int32_t getInt(uint32_t index) const   { EPH_ASSERT(index < numInts); return ints[index]; }
  float   getFloat(uint32_t index) const { EPH_ASSERT(index < numFloats); return floats[index]; }
  uint32_t getUInt(uint32_t index) const { EPH_ASSERT(index < numUInts); return uints[index]; }
  bool    getBool(uint32_t index) const  { EPH_ASSERT(index < numBools); return bools[index]; }
  const Vector3& getVector3(uint32_t index) const { EPH_ASSERT(index < numVector3s); return vector3s[index]; }

  void setInt(uint32_t index, int32_t value)    { EPH_ASSERT(index < numInts); ints[index] = value; }
  void setFloat(uint32_t index, float value)    { EPH_ASSERT(index < numFloats); floats[index] = value; }
  void setUInt(uint32_t index, uint32_t value)  { EPH_ASSERT(index < numUInts); uints[index] = value; }
  void setBool(uint32_t index, bool value)      { EPH_ASSERT(index < numBools); bools[index] = value; }
  void setVector3(uint32_t index, const Vector3& value) { EPH_ASSERT(index < numVector3s); vector3s[index] = value; }
};

//----------------------------------------------------------------------------------------------------------------------
// Message and parameter payload sent from a behaviour node to its behaviour,
// and the description of the behaviour's output control parameters that flows
// back the other way. The leading entries of each array may arrive as
// control-parameter inputs (counts below); the rest is plain message data.
struct BehaviourParameters
{
  // A single output control parameter slot the behaviour writes into. The type
  // value is a semantic id agreed between the network and the behaviour.
  struct OutputControlParam
  {
    int32_t type = 0;
    void*   data = nullptr;
  };

  int32_t*  ints       = nullptr;
  uint32_t  numInts    = 0;
  float*    floats     = nullptr;
  uint32_t  numFloats  = 0;
  uint32_t* uints      = nullptr;
  uint32_t  numUInts   = 0;
  bool*     bools      = nullptr;
  uint32_t  numBools   = 0;
  Vector3*  vector3s   = nullptr;
  uint32_t  numVector3s = 0;

  // How many leading entries of each array above are control-parameter inputs.
  uint32_t numInputCPInts     = 0;
  uint32_t numInputCPFloats   = 0;
  uint32_t numInputCPUInts    = 0;
  uint32_t numInputCPVector3s = 0;

  // Semantic ids of the control-parameter inputs/outputs, one entry per slot.
  int32_t* controlParameterInputTypes     = nullptr;
  uint32_t numControlParameterInputTypes  = 0;
  int32_t* controlParameterOutputTypes    = nullptr;
  uint32_t numControlParameterOutputTypes = 0;

  int32_t getInt(uint32_t index) const   { EPH_ASSERT(index < numInts); return ints[index]; }
  float   getFloat(uint32_t index) const { EPH_ASSERT(index < numFloats); return floats[index]; }
  uint32_t getUInt(uint32_t index) const { EPH_ASSERT(index < numUInts); return uints[index]; }
  bool    getBool(uint32_t index) const  { EPH_ASSERT(index < numBools); return bools[index]; }
  const Vector3& getVector3(uint32_t index) const { EPH_ASSERT(index < numVector3s); return vector3s[index]; }

  void setInt(uint32_t index, int32_t value)    { EPH_ASSERT(index < numInts); ints[index] = value; }
  void setFloat(uint32_t index, float value)    { EPH_ASSERT(index < numFloats); floats[index] = value; }
  void setUInt(uint32_t index, uint32_t value)  { EPH_ASSERT(index < numUInts); uints[index] = value; }
  void setBool(uint32_t index, bool value)      { EPH_ASSERT(index < numBools); bools[index] = value; }
  void setVector3(uint32_t index, const Vector3& value) { EPH_ASSERT(index < numVector3s); vector3s[index] = value; }
};

//----------------------------------------------------------------------------------------------------------------------
// Animation guidance passed to a behaviour: the animated pose of the rig parts
// in world space. partTMs[i] corresponds to rig part i.
struct AnimationData
{
  const Matrix34* partTMs = nullptr;
  int32_t         numParts = 0;
};

} // namespace eph
