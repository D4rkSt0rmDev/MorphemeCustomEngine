#pragma once

namespace CustomEngine
{

class RenderSystem;
class PhysXSystem;
class LevelEditor;

// Main loop: fixed-timestep simulation (behaviours -> PhysX), variable-rate
// rendering, and the level editor UI.
class GameLoop
{
public:
    GameLoop();
    ~GameLoop();

    void Run(
        RenderSystem*   renderSys,
        PhysXSystem*    physxSys,
        LevelEditor*    editor);

private:
    bool m_isRunning = false;
};

} // namespace CustomEngine
