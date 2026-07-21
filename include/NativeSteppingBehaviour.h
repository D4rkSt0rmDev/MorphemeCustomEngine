#pragma once

#include <PxPhysicsAPI.h>
#include "NativeBehaviourManager.h"

namespace CustomEngine
{

class NativeActiveRagdoll;

class NativeSteppingBehaviour : public INativeBehaviour
{
public:
    NativeSteppingBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll);
    ~NativeSteppingBehaviour() override;

    void Update(float dt) override;

private:
    NativeBehaviourManager* m_manager;
    NativeActiveRagdoll* m_ragdoll;
};

} // namespace CustomEngine
