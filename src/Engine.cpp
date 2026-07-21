#include "Engine.h"
#include <iostream>

#include <windows.h>
#include <dbghelp.h>
#include <cstdio>
#pragma comment(lib, "dbghelp.lib")

namespace
{
void PrintSymbol(const void* addr)
{
    char buf[sizeof(SYMBOL_INFO) + 256] = {};
    SYMBOL_INFO* sym = (SYMBOL_INFO*)buf;
    sym->SizeOfStruct = sizeof(SYMBOL_INFO);
    sym->MaxNameLen = 255;
    DWORD64 disp = 0;
    if (SymFromAddr(GetCurrentProcess(), (DWORD64)(uintptr_t)addr, &disp, sym))
    {
        std::printf(" %s + 0x%llX", sym->Name, (unsigned long long)disp);
        DWORD lineDisp = 0;
        IMAGEHLP_LINE line = { sizeof(IMAGEHLP_LINE) };
        if (SymGetLineFromAddr(GetCurrentProcess(), (DWORD)(uintptr_t)addr, &lineDisp, &line))
            std::printf(" [%s:%lu]", line.FileName, line.LineNumber);
    }
}
// Prints where a fatal exception happened (module + offset) before dying,
// so crashes are diagnosable from the redirected log.
LONG WINAPI CrashLogger(EXCEPTION_POINTERS* info)
{
    const DWORD code = info->ExceptionRecord->ExceptionCode;
    if (code < 0xC0000000) return EXCEPTION_CONTINUE_SEARCH; // ignore non-fatal
    // The MSVC C++ EH exception is the normal throw/catch mechanism (used
    // internally by many system DLLs, e.g. the shell's CoreMessaging/
    // CoreUIComponents COM code); it is not a crash and is almost always
    // caught further up the stack. Logging it here just floods the crash
    // log (seen: 10k+ entries in one session) with non-fatal noise.
    if (code == 0xE06D7363) return EXCEPTION_CONTINUE_SEARCH;

    void* addr = info->ExceptionRecord->ExceptionAddress;
    HMODULE mod = nullptr;
    char modName[MAX_PATH] = "<unknown>";
    if (GetModuleHandleExA(
            GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
            GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
            (LPCSTR)addr, &mod) && mod)
    {
        GetModuleFileNameA(mod, modName, sizeof(modName));
    }
    std::printf("\n*** FATAL EXCEPTION 0x%08lX at %p (%s + 0x%p) ***\n",
        code, addr, modName,
        (void*)((uintptr_t)addr - (uintptr_t)mod));
    if (code == EXCEPTION_ACCESS_VIOLATION &&
        info->ExceptionRecord->NumberParameters >= 2)
    {
        std::printf("  %s access at 0x%p\n",
            info->ExceptionRecord->ExceptionInformation[0] ? "write" : "read",
            (void*)info->ExceptionRecord->ExceptionInformation[1]);
    }
    SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME | SYMOPT_DEFERRED_LOADS);
    SymInitialize(GetCurrentProcess(), nullptr, TRUE);
    std::printf("  faulting instruction:");
    PrintSymbol(addr);
    std::printf("\n");

    // On x86 a call through a bad pointer leaves the return address at [ESP].
    // Resolve the top stack entries to module+offset to identify the caller.
#ifndef _WIN64
    const DWORD* stack = (const DWORD*)(uintptr_t)info->ContextRecord->Esp;
    for (int i = 0; i < 96; ++i)
    {
        HMODULE m = nullptr;
        char name[MAX_PATH];
        if (GetModuleHandleExA(
                GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                (LPCSTR)(uintptr_t)stack[i], &m) && m)
        {
            GetModuleFileNameA(m, name, sizeof(name));
            std::printf("  stack[%02d] = 0x%08lX (%s + 0x%08lX)",
                i, stack[i], name, stack[i] - (DWORD)(uintptr_t)m);
            PrintSymbol((const void*)(uintptr_t)stack[i]);
            std::printf("\n");
        }
    }
#endif
    std::fflush(stdout);
    return EXCEPTION_CONTINUE_SEARCH;
}
} // anonymous namespace

namespace CustomEngine
{

Engine::Engine()
{
    m_gameLoop = std::make_unique<GameLoop>();
    m_renderSystem = std::make_unique<RenderSystem>();
    m_physXSystem = std::make_unique<PhysXSystem>();
}

Engine::~Engine()
{
    if (m_isInitialized)
    {
        Shutdown();
    }
}

bool Engine::Init()
{
    std::cout << "[Engine] Starting initialization...\n";

    // 1. Renderer (window + GL context + ImGui).
    if (!m_renderSystem->Init())
    {
        std::cerr << "[Engine] Failed to initialize RenderSystem.\n";
        return false;
    }

    // 2. PhysX (foundation, SDK, scene, ground plane).
    if (!m_physXSystem->Init())
    {
        std::cerr << "[Engine] Failed to initialize PhysXSystem.\n";
        return false;
    }

    // 3. Level + editor.
    m_level = std::make_unique<Level>(m_physXSystem.get());

    m_editor = std::make_unique<LevelEditor>(
        m_level.get(), m_physXSystem.get(), m_renderSystem.get());

    m_isInitialized = true;
    std::cout << "[Engine] Initialization complete.\n";
    return true;
}

void Engine::Run()
{
    if (!m_isInitialized) return;

    m_gameLoop->Run(
        m_renderSystem.get(),
        m_physXSystem.get(),
        m_editor.get());
}

void Engine::Shutdown()
{
    std::cout << "[Engine] Shutting down subsystems...\n";

    m_level.reset();            // destroy level actors while the scene is alive
    m_physXSystem->Shutdown();
    m_renderSystem->Shutdown();

    m_isInitialized = false;
}

} // namespace CustomEngine

// ==========================================
// Entry point
// ==========================================
int main(int argc, char** argv)
{
    // Unbuffered stdout so logs survive a crash when output is redirected.
    setvbuf(stdout, nullptr, _IONBF, 0);
    setvbuf(stderr, nullptr, _IONBF, 0);
    AddVectoredExceptionHandler(1, CrashLogger);

    CustomEngine::Engine engine;
    if (engine.Init())
    {
        engine.Run();
    }

    return 0;
}
