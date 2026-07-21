@echo off
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars32.bat" >nul
cl /nologo /O2 /EHsc launcher.cpp /Fe:morphemeConnect_patchlauncher.exe /link psapi.lib
