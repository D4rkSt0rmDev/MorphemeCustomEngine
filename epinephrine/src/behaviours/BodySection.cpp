// BodySection module implementation (ported from BodySectionImpl.cpp and the module's
// junction connections).

#include "epinephrine/behaviours/BodySection.h"

#include "epinephrine/behaviours/BodyFrame.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/Junction.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
BodySection::BodySection(ModuleCon* moduleCon) :
  Module(moduleCon),
  m_rotate(moduleCon),
  m_position(moduleCon),
  m_owner(0),
  m_isUpper(false),
  m_positionInJunction(0),
  m_rotateInJunction(0),
  m_translationReqJunction(0),
  m_intermediateRRJunction(0),
  m_oneWayRRJunction(0)
{
}

//----------------------------------------------------------------------------------------------------------------------
BodySection::~BodySection()
{
  if (m_positionInJunction) m_positionInJunction->destroy();
  if (m_rotateInJunction) m_rotateInJunction->destroy();
  if (m_translationReqJunction) m_translationReqJunction->destroy();
  if (m_intermediateRRJunction) m_intermediateRRJunction->destroy();
  if (m_oneWayRRJunction) m_oneWayRRJunction->destroy();
}

//----------------------------------------------------------------------------------------------------------------------
void BodySection::create(MyNetwork* owner, int childIndex, bool isUpper, BodyFrame* bodyFrame)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_isUpper = isUpper;

  m_rotate.create(this, -1);
  m_position.create(this, -1);

  // in.translationRequest = priority(feedIn.translationRequest, in.translationRequest)
  m_positionInJunction = Junction::create(2, Junction::priority);
  m_positionInJunction->getEdges()[0].reinit((const char*)&feedIn.translationRequest, &feedIn.translationRequestImportance);
  m_positionInJunction->getEdges()[1].reinit((const char*)&in.translationRequest, &in.translationRequestImportance);

  // in.rotationRequest = priority(feedIn.rotationRequest, in.rotationRequest)
  m_rotateInJunction = Junction::create(2, Junction::priority);
  m_rotateInJunction->getEdges()[0].reinit((const char*)&feedIn.rotationRequest, &feedIn.rotationRequestImportance);
  m_rotateInJunction->getEdges()[1].reinit((const char*)&in.rotationRequest, &in.rotationRequestImportance);

  // out.translationRequest = average(position.translationUnsupportedRequest, position.translationRequest)
  m_translationReqJunction = Junction::create(2, Junction::average);
  m_translationReqJunction->getEdges()[0].reinit(
    (const char*)&m_position.out.translationUnsupportedRequest, &m_position.out.translationUnsupportedRequestImportance);
  m_translationReqJunction->getEdges()[1].reinit(
    (const char*)&m_position.out.translationRequest, &m_position.out.translationRequestImportance);

  // out.intermediateRR = average(rotate.rotationUnsupportedRequest, rotate.rotationRequest)
  m_intermediateRRJunction = Junction::create(2, Junction::average);
  m_intermediateRRJunction->getEdges()[0].reinit(
    (const char*)&m_rotate.out.rotationUnsupportedRequest, &m_rotate.out.rotationUnsupportedRequestImportance);
  m_intermediateRRJunction->getEdges()[1].reinit(
    (const char*)&m_rotate.out.rotationRequest, &m_rotate.out.rotationRequestImportance);

  // (lower body only) out.oneWayRotationRequest = priority(rotate.oneWayRotationRequest,
  //   bodyFrame.out.pelvisRotationRequest)
  m_oneWayRRJunction = Junction::create(2, Junction::priority);
  m_oneWayRRJunction->getEdges()[0].reinit(
    (const char*)&m_rotate.out.oneWayRotationRequest, &m_rotate.out.oneWayRotationRequestImportance);
  m_oneWayRRJunction->getEdges()[1].reinit(
    (const char*)&bodyFrame->out.pelvisRotationRequest, &bodyFrame->out.pelvisRotationRequestImportance);
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BodySection::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
Module* BodySection::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 2);
  return index == 0 ? (Module*)&m_rotate : (Module*)&m_position;
}

//----------------------------------------------------------------------------------------------------------------------
const char* BodySection::getChildName(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 2);
  return index == 0 ? "rotate" : "position";
}

//----------------------------------------------------------------------------------------------------------------------
void BodySection::combineInputs()
{
  // in.translationRequest / in.rotationRequest get priority as they are an order from above
  m_position.in.translationRequestImportance =
    m_positionInJunction->combinePriority(&m_position.in.translationRequest);
  m_rotate.in.rotationRequestImportance =
    m_rotateInJunction->combinePriority(&m_rotate.in.rotationRequest);

  // feedIn.oneWayTranslationRequest / oneWayRotationRequest = owner.feedIn.oneWay* (direct)
  m_position.feedIn.oneWayTranslationRequest = feedIn.oneWayTranslationRequest;
  m_position.feedIn.oneWayTranslationRequestImportance = feedIn.oneWayTranslationRequestImportance;
  m_rotate.feedIn.oneWayRotationRequest = feedIn.oneWayRotationRequest;
  m_rotate.feedIn.oneWayRotationRequestImportance = feedIn.oneWayRotationRequestImportance;
}

//----------------------------------------------------------------------------------------------------------------------
void BodySection::combineOutputs()
{
  // out.oneWayTranslationRequest = position.out.oneWayTranslationRequest (direct)
  out.oneWayTranslationRequest = m_position.out.oneWayTranslationRequest;
  out.oneWayTranslationRequestImportance = m_position.out.oneWayTranslationRequestImportance;

  // out.translationRequest = average(position.translationUnsupportedRequest, position.translationRequest)
  out.translationRequestImportance = m_translationReqJunction->combineAverage(&out.translationRequest);

  // out.intermediateRR = average(rotate.rotationUnsupportedRequest, rotate.rotationRequest)
  out.intermediateRRImportance = m_intermediateRRJunction->combineAverage(&out.intermediateRR);

  // out.rotationRequest = priority(out.intermediateRR, freeFallManagement [not ported]) -> just the
  // intermediate value for now.
  out.rotationRequest = out.intermediateRR;
  out.rotationRequestImportance = out.intermediateRRImportance;

  if (m_isUpper)
  {
    // (upper) out.oneWayRotationRequest = rotate.out.oneWayRotationRequest (direct)
    out.oneWayRotationRequest = m_rotate.out.oneWayRotationRequest;
    out.oneWayRotationRequestImportance = m_rotate.out.oneWayRotationRequestImportance;
  }
  else
  {
    // (lower) out.oneWayRotationRequest = priority(rotate.oneWayRotationRequest, bodyFrame.pelvisRotationRequest)
    out.oneWayRotationRequestImportance = m_oneWayRRJunction->combinePriority(&out.oneWayRotationRequest);
  }
}

} // namespace eph
