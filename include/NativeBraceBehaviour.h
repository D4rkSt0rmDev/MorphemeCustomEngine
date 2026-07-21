#pragma once

#include "NativeBehaviourManager.h"
#include "NativeActiveRagdoll.h"

namespace CustomEngine
{

class NativeBraceBehaviour : public INativeBehaviour
{
public:
    NativeBraceBehaviour(NativeActiveRagdoll* ragdoll, NativeBehaviourManager* manager);
    virtual ~NativeBraceBehaviour() = default;

    virtual void Update(float dt) override;

private:
    NativeActiveRagdoll* m_ragdoll;
    NativeBehaviourManager* m_manager;
};

} // namespace CustomEngine
