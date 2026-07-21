#include "epinephrine/core/BodyDef.h"

#include <cstring>

#include "epinephrine/core/Defines.h"
#include "epinephrine/core/LimbDef.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
uint32_t BodyDef::getLimbIndexFromName(const char* limbName, bool matchPartial) const
{
  for (uint32_t i = 0 ; i < m_numLimbs; ++i)
  {
    const LimbDef* limb = m_limbDefs[i];
    if (matchPartial)
    {
      if (strstr(limb->m_name, limbName) != 0)
        return (int32_t)i;
    }
    else
    {
      if (strcmp(limbName, limb->m_name) == 0)
        return (int32_t)i;
    }
  }
  return 0xFFFFFFFF;
}

//----------------------------------------------------------------------------------------------------------------------
const char* BodyDef::getLimbNameFromIndex(uint16_t i) const
{
  EPH_ASSERT(i < m_numLimbs);

  return i < m_numLimbs ? m_limbDefs[i]->m_name : (char*)0;
}

//----------------------------------------------------------------------------------------------------------------------
uint32_t BodyDef::getLimbNames(char* names, uint16_t nameLength) const
{
  for (uint16_t i = 0; i < m_numLimbs; ++i)
  {
    strncpy_s(&names[nameLength * i], nameLength, getLimbNameFromIndex(i), _TRUNCATE);
  }
  return m_numLimbs;
}

} // namespace eph
