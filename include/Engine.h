#pragma once

#include <memory>
#include "GameLoop.h"
#include "PhysXSystem.h"
#include "RenderSystem.h"
#include "Level.h"
#include "LevelEditor.h"

namespace CustomEngine
{

class Engine
{
public:
    Engine();
    ~Engine();

    // Initializes all subsystems (Graphics, Physics, Editor).
    bool Init();

    // Starts the main game loop.
    void Run();

    // Tears down all subsystems in reverse order.
    void Shutdown();

private:
    std::unique_ptr<GameLoop>       m_gameLoop;
    std::unique_ptr<RenderSystem>   m_renderSystem;
    std::unique_ptr<PhysXSystem>    m_physXSystem;
    std::unique_ptr<Level>          m_level;
    std::unique_ptr<LevelEditor>    m_editor;

    bool m_isInitialized = false;
};

} // namespace CustomEngine
