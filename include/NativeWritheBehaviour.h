#pragma once

#include "NativeBehaviourManager.h"
#include "NativeActiveRagdoll.h"

namespace CustomEngine
{

class NativeWritheBehaviour : public INativeBehaviour
{
public:
    NativeWritheBehaviour(NativeBehaviourManager* manager, NativeActiveRagdoll* ragdoll);
    ~NativeWritheBehaviour() override = default;

    void Update(float dt) override;

private:
    NativeBehaviourManager* m_manager;
    NativeActiveRagdoll* m_ragdoll;
    float m_time;
};

} // namespace CustomEngine
