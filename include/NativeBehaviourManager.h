#pragma once

#include "PxPhysicsAPI.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <memory>

namespace CustomEngine
{

class NativeActiveRagdoll;

struct ControlRequest
{
    physx::PxQuat targetLocalRot;
    float stiffness;
    float damping;
    float weight;

    ControlRequest() 
        : targetLocalRot(physx::PxIdentity)
        , stiffness(0.0f)
        , damping(0.0f)
        , weight(0.0f)
    {}

    ControlRequest(physx::PxQuat rot, float stiff, float damp, float w)
        : targetLocalRot(rot)
        , stiffness(stiff)
        , damping(damp)
        , weight(w)
    {}
};

class INativeBehaviour
{
public:
    virtual ~INativeBehaviour() = default;
    virtual void Update(float dt) = 0;

    // Toggled from the UI; the manager skips disabled behaviours.
    bool enabled = true;
};

class NativeBehaviourManager
{
public:
    NativeBehaviourManager(NativeActiveRagdoll* ragdoll);
    ~NativeBehaviourManager();

    void RegisterBehaviour(std::shared_ptr<INativeBehaviour> behaviour);
    
    // Allows behaviours to submit a control request for a specific bone
    void SubmitRequest(const char* boneName, const ControlRequest& request);
    
    // Evaluates behaviours and applies blended requests to the active ragdoll
    void Update(float dt);

private:
    NativeActiveRagdoll* m_ragdoll;
    std::vector<std::shared_ptr<INativeBehaviour>> m_behaviours;
    std::unordered_map<std::string, std::vector<ControlRequest>> m_requests;
};

} // namespace CustomEngine
