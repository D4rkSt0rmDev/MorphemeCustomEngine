# Hallazgo 2026-07-13 — el pipeline de compilación SÍ funciona

Capturado de `C:\ProgramData\NaturalMotion\morphemeConnect_3.6.2_win32\tempOutput1\assetManager`
tras abrir `networks/mcpTest.mcn` en Connect 3.6.2 en modo **GUI** (`morphemeConnect.exe -script ...`,
sin `-nogui`).

## Lo importante
- La API `mcn.export(...)` devuelve **false / NetworkExportError / "Export failed"** SIEMPRE
  (headless y GUI, red propia y red de muestra, con y sin el parche de DLL). Es un **callejón
  sin salida**, NO un gate de licencia. El parche de `morphemeConnectCore.dll` (mcConnectBridge)
  resultó **innecesario**.
- La vía que **sí produce binarios** es el **preview/process** interno de Connect (lo que dispara
  la GUI al abrir la red). Genera:
  - `currentRunNetwork.xml` — el XML intermedio ME (lo que `mcn.export` debía dar).
  - `runtimeBinary/*.nmb` — bundle de runtime COMPILADO (aquí `animBrowserNetwork.nmb`, la red
    de preview del anim browser previsualizando `testAnims`).
  - `.nsa` (animaciones), `.mrarig` / `.mrctrl` (rig + controller compilados).
  - Log: `Asset compiler succeeded (rc=1)`.
- El asset compiler usado (bundled en el install):
  `bin\euphoria_release\morphemeAssetCompiler_target_LE32.exe`
  con `-plugin acPluginPhysX3 -plugin acPluginEuphoria`.

## Próximo paso (tras la reinstalación de Connect + rutas exactas del usuario)
1. Dirigir deliberadamente el **process/runtime-target** para compilar la red COMPLETA
   (`mcpTest.mcn`, la state machine), no solo el anim browser. Buscar la API lua: `target.*`,
   `previewScript`, o el "Export and Process" del menú por una ruta que no pase por `mcn.export`.
   Alternativa directa: alimentar `currentRunNetwork.xml` (o un XML equivalente exportado) al
   `morphemeAssetCompiler_target_LE32.exe` a mano con los mismos flags.
2. Cargar el `.nmb` resultante en el motor. Recordar: requiere el rebuild con `MORPHEME_CONNECT_362`
   para assets 3.6.2 (excluyente con el bundle 5.2 actual).
