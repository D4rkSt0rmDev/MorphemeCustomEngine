#pragma once

#include <PxPhysicsAPI.h>
#include "NativeBehaviourManager.h"

namespace CustomEngine
{

class NativeActiveRagdoll;

class NativeLookBehaviour : public INativeBehaviour
{
public:
    explicit NativeLookBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll);
    ~NativeLookBehaviour() override;

    void Update(float dt) override;

private:
    NativeBehaviourManager* m_manager;
    NativeActiveRagdoll* m_ragdoll;
};

} // namespace CustomEngine
