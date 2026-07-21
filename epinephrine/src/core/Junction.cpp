#include "epinephrine/core/Junction.h"

namespace eph
{

const float g_minImportanceForJunction = 0.00001f;

//----------------------------------------------------------------------------------------------------------------------
Junction* Junction::create(uint32_t numEdges, CombineType combineType)
{
  EPH_ASSERT(numEdges > 0);
  char* mem = new char[getMemoryRequirements(numEdges)];
  Junction* result = new (mem) Junction();
  result->m_combineType = combineType;
  result->m_numEdges = numEdges;
  return result;
}

//----------------------------------------------------------------------------------------------------------------------
void Junction::destroy()
{
  char* mem = (char*)this;
  delete[] mem;
}

} // namespace eph
