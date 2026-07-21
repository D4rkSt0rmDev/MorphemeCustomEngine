// BalanceManagement module implementation (ported from BalanceManagementImpl.cpp and the
// module's junction connections).

#include "epinephrine/behaviours/BalanceManagement.h"

#include "epinephrine/behaviours/MyNetwork.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void BalanceManagement::create(MyNetwork* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
  m_staticBalance.create(this, -1);
  m_steppingBalance.create(this, -1);
}

//----------------------------------------------------------------------------------------------------------------------
const Module* BalanceManagement::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
Module* BalanceManagement::getChild(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 2);
  return index == 0 ? (Module*)&m_staticBalance : (Module*)&m_steppingBalance;
}

//----------------------------------------------------------------------------------------------------------------------
const char* BalanceManagement::getChildName(int32_t index) const
{
  EPH_ASSERT(index >= 0 && index < 2);
  return index == 0 ? "staticBalance" : "steppingBalance";
}

//----------------------------------------------------------------------------------------------------------------------
void BalanceManagement::combineOutputs()
{
  // out.pelvisRelSupport = priority(staticBalance.pelvisRelSupport, balancePoser.pelvisRelSupport
  //   [not ported]) -> just the static balance value for now.
  out.pelvisRelSupport = m_staticBalance.out.pelvisRelSupport;
  out.pelvisRelSupportImportance = m_staticBalance.out.pelvisRelSupportImportance;

  // out.headRelChestOrientation = priority(staticBalance.headRelChestOrientation,
  //   balancePoser.headRelChestOrientation [not ported])
  for (uint32_t i = 0; i < NetworkConstants::networkMaxNumHeads; ++i)
  {
    out.headRelChestOrientation[i] = m_staticBalance.out.headRelChestOrientation[i];
    out.headRelChestOrientationImportance[i] = m_staticBalance.out.headRelChestOrientationImportance[i];
  }
}

} // namespace eph
