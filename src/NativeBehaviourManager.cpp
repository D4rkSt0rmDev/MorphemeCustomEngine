#include "NativeBehaviourManager.h"
#include "NativeActiveRagdoll.h"

namespace CustomEngine
{

NativeBehaviourManager::NativeBehaviourManager(NativeActiveRagdoll* ragdoll)
    : m_ragdoll(ragdoll)
{
}

NativeBehaviourManager::~NativeBehaviourManager()
{
}

void NativeBehaviourManager::RegisterBehaviour(std::shared_ptr<INativeBehaviour> behaviour)
{
    if (behaviour)
    {
        m_behaviours.push_back(behaviour);
    }
}

void NativeBehaviourManager::SubmitRequest(const char* boneName, const ControlRequest& request)
{
    if (boneName && request.weight > 0.0f)
    {
        m_requests[boneName].push_back(request);
    }
}

void NativeBehaviourManager::Update(float dt)
{
    // Clear past requests before collecting new ones from behaviours
    m_requests.clear();

    // Call Update on all registered behaviours
    for (auto& behaviour : m_behaviours)
    {
        if (behaviour->enabled)
            behaviour->Update(dt);
    }

    // Blend and apply requests
    for (const auto& pair : m_requests)
    {
        const std::string& boneName = pair.first;
        const std::vector<ControlRequest>& reqs = pair.second;

        if (reqs.empty())
        {
            continue;
        }

        // For simplicity, max weight wins strategy to blend competing requests
        const ControlRequest* bestReq = &reqs[0];
        for (size_t i = 1; i < reqs.size(); ++i)
        {
            if (reqs[i].weight > bestReq->weight)
            {
                bestReq = &reqs[i];
            }
        }

        // Apply to active ragdoll
        if (m_ragdoll)
        {
            m_ragdoll->SetMuscleDrive(boneName.c_str(), bestReq->targetLocalRot, bestReq->stiffness, bestReq->damping);
        }
    }

    // Default pose-hold: every joint no behaviour claimed this step is driven
    // back to its bind orientation with moderate stiffness. Without this,
    // unclaimed limbs have no muscle tone at all and dangle like a dead
    // ragdoll (and stale drives from a behaviour that stopped firing would
    // stay latched forever). Legs get a stiffer hold since they carry the
    // body's weight.
    if (m_ragdoll)
    {
        for (auto* bone : m_ragdoll->GetBones())
        {
            if (!bone || !bone->parentJoint) continue;
            if (m_requests.find(bone->name) != m_requests.end()) continue;

            const bool weightBearing =
                bone->name.find("Leg") != std::string::npos ||
                bone->name.find("Foot") != std::string::npos;
            m_ragdoll->SetMuscleDrive(bone->name.c_str(),
                                      physx::PxQuat(physx::PxIdentity),
                                      weightBearing ? 5000.0f : 1000.0f,
                                      weightBearing ? 350.0f : 100.0f);
        }
    }
}

} // namespace CustomEngine
