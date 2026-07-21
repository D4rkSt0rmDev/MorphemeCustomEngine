// morphemeConnect_patchlauncher.exe
// -----------------------------------------------------------------------------
// Launches morpheme Connect 3.6.2 (morphemeConnect.exe) forwarding all command
// line arguments, then live-patches the three license/enablement checks inside
// morphemeConnectCore.dll so that network export (mcn.export) is no longer gated.
//
// Each of the three functions is `mov al, [global_bool]; ret` (a0 xx xx xx xx c3).
// We overwrite the first 3 bytes with `mov al, 1; ret` (b0 01 c3) so they always
// report the feature as enabled. Offsets verified against this machine's DLL
// (image base 0x10000000; RVAs below), see tools/mcp-connect/patch_dll.py notes.
//
// Build (32-bit, to match the x86 target):
//   cl /O2 /EHsc launcher.cpp /Fe:morphemeConnect_patchlauncher.exe /link psapi.lib
//
// Nothing is written to disk in Program Files; the patch lives only in the
// child process memory and disappears when it exits. No elevation required.
// -----------------------------------------------------------------------------

#include <windows.h>
#include <psapi.h>
#include <stdio.h>
#include <string>

static const char* DEFAULT_EXE =
    "C:\\Program Files (x86)\\NaturalMotion\\morphemeConnect 3.6.2\\bin\\morphemeConnect.exe";

// RVAs of the three checks within morphemeConnectCore.dll.
static const DWORD RVA_isPhysicsEnabled  = 0x2d9540;
static const DWORD RVA_isKinectEnabled   = 0x2d9550;
static const DWORD RVA_isEuphoriaEnabled = 0x2d9560;

static const BYTE PATCH[3] = { 0xB0, 0x01, 0xC3 }; // mov al,1 ; ret

static HMODULE FindModule(HANDLE proc, const char* wantName) {
    HMODULE mods[1024];
    DWORD needed = 0;
    if (!EnumProcessModules(proc, mods, sizeof(mods), &needed))
        return NULL;
    const unsigned n = needed / sizeof(HMODULE);
    for (unsigned i = 0; i < n; ++i) {
        char name[MAX_PATH];
        if (GetModuleBaseNameA(proc, mods[i], name, sizeof(name)) &&
            _stricmp(name, wantName) == 0)
            return mods[i];
    }
    return NULL;
}

static bool PatchSite(HANDLE proc, BYTE* base, DWORD rva, const char* label) {
    BYTE* addr = base + rva;
    BYTE cur[6] = {0};
    SIZE_T got = 0;
    if (!ReadProcessMemory(proc, addr, cur, sizeof(cur), &got) || got != sizeof(cur)) {
        fprintf(stderr, "[patcher] read failed at %s (%p)\n", label, addr);
        return false;
    }
    // Sanity: expect `a0 xx xx xx xx c3` (mov al,[abs]; ret). Skip if already patched.
    if (cur[0] == PATCH[0] && cur[1] == PATCH[1] && cur[2] == PATCH[2]) {
        fprintf(stderr, "[patcher] %s already patched\n", label);
        return true;
    }
    if (cur[0] != 0xA0 || cur[5] != 0xC3) {
        fprintf(stderr, "[patcher] UNEXPECTED bytes at %s: %02x %02x %02x %02x %02x %02x\n",
                label, cur[0], cur[1], cur[2], cur[3], cur[4], cur[5]);
        return false;
    }
    DWORD oldProt = 0;
    if (!VirtualProtectEx(proc, addr, sizeof(PATCH), PAGE_EXECUTE_READWRITE, &oldProt)) {
        fprintf(stderr, "[patcher] VirtualProtectEx failed at %s\n", label);
        return false;
    }
    SIZE_T wrote = 0;
    bool ok = WriteProcessMemory(proc, addr, PATCH, sizeof(PATCH), &wrote) && wrote == sizeof(PATCH);
    DWORD tmp = 0;
    VirtualProtectEx(proc, addr, sizeof(PATCH), oldProt, &tmp);
    if (ok) {
        FlushInstructionCache(proc, addr, sizeof(PATCH));
        fprintf(stderr, "[patcher] patched %s\n", label);
    } else {
        fprintf(stderr, "[patcher] write failed at %s\n", label);
    }
    return ok;
}

int main() {
    // Resolve exe path (env override wins, else the default install path).
    std::string exe;
    {
        char buf[1024];
        DWORD n = GetEnvironmentVariableA("MC_EXE", buf, sizeof(buf));
        exe = (n > 0 && n < sizeof(buf)) ? std::string(buf) : std::string(DEFAULT_EXE);
    }

    // Working directory = the exe's folder (Connect loads sibling DLLs/resources).
    std::string workdir = exe;
    size_t slash = workdir.find_last_of("\\/");
    if (slash != std::string::npos) workdir.resize(slash);

    // Build child command line: "<exe>" + our own forwarded args (everything after
    // argv[0] on the launcher's command line).
    std::string cmd = "\"" + exe + "\"";
    {
        const char* raw = GetCommandLineA();
        // Skip the launcher's own argv[0] (handles a quoted or bare first token).
        const char* p = raw;
        if (*p == '"') { ++p; while (*p && *p != '"') ++p; if (*p == '"') ++p; }
        else { while (*p && *p != ' ' && *p != '\t') ++p; }
        cmd += p; // includes the leading space before the first forwarded arg
    }

    std::string mutableCmd = cmd; // CreateProcessA may modify the buffer
    STARTUPINFOA si = { sizeof(si) };
    PROCESS_INFORMATION pi = {0};
    if (!CreateProcessA(exe.c_str(), &mutableCmd[0], NULL, NULL, TRUE,
                        0, NULL, workdir.c_str(), &si, &pi)) {
        fprintf(stderr, "[patcher] CreateProcess failed (%lu) for %s\n", GetLastError(), exe.c_str());
        return 1;
    }

    // Poll for morphemeConnectCore.dll, then patch. It is mapped during process
    // init, well before any script runs mcn.export, so this races comfortably ahead.
    HMODULE dll = NULL;
    for (int i = 0; i < 20000; ++i) { // up to ~40s
        dll = FindModule(pi.hProcess, "morphemeConnectCore.dll");
        if (dll) break;
        if (WaitForSingleObject(pi.hProcess, 0) == WAIT_OBJECT_0) break; // child died
        Sleep(2);
    }
    if (dll) {
        BYTE* base = (BYTE*)dll;
        PatchSite(pi.hProcess, base, RVA_isPhysicsEnabled,  "isPhysicsEnabled");
        PatchSite(pi.hProcess, base, RVA_isKinectEnabled,   "isKinectEnabled");
        PatchSite(pi.hProcess, base, RVA_isEuphoriaEnabled, "isEuphoriaEnabled");
    } else {
        fprintf(stderr, "[patcher] morphemeConnectCore.dll not found; running unpatched\n");
    }

    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD code = 0;
    GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return (int)code;
}
