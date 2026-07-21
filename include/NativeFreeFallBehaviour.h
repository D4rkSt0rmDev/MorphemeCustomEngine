#pragma once

#include "NativeBehaviourManager.h"
#include "NativeActiveRagdoll.h"

namespace CustomEngine
{

class NativeFreeFallBehaviour : public INativeBehaviour
{
public:
    NativeFreeFallBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll);
    virtual ~NativeFreeFallBehaviour() = default;

    virtual void Update(float dt) override;

private:
    NativeBehaviourManager* m_manager;
    NativeActiveRagdoll* m_ragdoll;
    float m_phase;
};

} // namespace CustomEngine
