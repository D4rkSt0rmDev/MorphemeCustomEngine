# TODO mañana — desbloquear export `.mcn` → `.nmb`

## Estado actual (2026-07-12)

El **authoring vía MCP funciona al 100%**. Lo que falta es el paso de *export*, que
está bloqueado por un gate de licencia/habilitación en la instalación headless.

### Ya hecho y verificado
- Network completo: `networks/mcpTest.mcn` — `TestSM` con estados Idle/Walk (blend
  trees con `AnimWithEvents`), transiciones con `ControlParamTest`, control param `Speed`.
- Anims: `networks/source/testAnims.xmd` (XMD ASCII hecho a mano, 3 huesos, ciclos
  Idle/Walk).
- Rig: `networks/rigs/testRig.mcarig` + `.mcskin` (generados con `anim.createRig`).
- Takes asignados y **validan** (`anim.takeExists` = true) usando rutas
  `$(RootDir)\...` con **backslashes** (con `/` da `LocationNotFound`).

### Dónde se rompe
`mcn.export(...)` → `result=false`, `errors={message="Error exporting network",
name="NetworkExportError"}`, `app.getLastError()="Export failed"`.
Falla **también en la red interna de Connect** (`bin/resources/assetManagerNetwork/
assetManagerNetwork.mcn`, sin física ni euphoria) → NO es culpa del network, es un
**gate de entorno/licencia** sobre el export.

## Causa raíz

- Único plugin cargado: `NodeLockedLicencePlugin.dll`; `mcn.inCommandLineMode()` = true.
- El proyecto de la comunidad `C:\Users\admcc\Downloads\Morpheme-Euphoria-Fixed-main`
  usa **exactamente** `project.open` / `mcn.open` / `mcn.export` con `-nogui -script`
  (ver `morpheme/tools/assetExporter/.../Core/MorphemeConnectExporter.cs:271,324,388`)
  → **el método es correcto**.
- La diferencia: lo lanzan con `morphemeConnect_launcher.exe`, que **hookea**
  `morphemeConnectCore.dll` para forzar a `true` estos checks:
  - `isEuphoriaEnabled`  (offset 0x2E9560 rel. a imagebase IDA 0x67370000)
  - `isKinectEnabled`    (0x2E9550)
  - `isPhysicsEnabled`   (0x2E9540)
  - Fuente del hook: `morpheme/hooking/main.cpp` + `morphemeConnectCore_magicnums.h`.

El MCP arranca `morphemeConnect.exe` **crudo** (sin el hook) → export bloqueado.

## Plan para mañana

### Opción A (recomendada) — lanzar Connect con el launcher-hook desde el MCP
1. Compilar / localizar `morphemeConnect_launcher.exe` (ya hay un build en
   `Downloads/Morpheme-Euphoria-Fixed-main/morpheme/hooking/Debug/morphemeConnect_launcher.exe`).
   Revisar que arranca la instalación de `C:\Program Files (x86)\NaturalMotion\
   morphemeConnect 3.6.2\bin\morphemeConnect.exe` (el launcher hace CreateProcess de
   `"morphemeConnect.exe"` a secas → hay que ejecutarlo con ese CWD, o adaptar el path).
2. Modificar `tools/mcp-connect/server.js`: en vez de invocar `morphemeConnect.exe
   -nogui -script <wrapper>` directamente, invocar vía el launcher hookeado.
   OJO: el launcher actual **no** pasa `-nogui -script`; hay que:
   - o bien añadirle esos args al `CreateProcess` del launcher (editar `main.cpp`
     línea ~28: `char cmd[] = "morphemeConnect.exe";` → añadir la command line con
     `-nogui -script <wrapper.lua>`), recompilar, y llamarlo desde el server;
   - o bien replicar el hook directamente en el server (inyección) — más frágil.
3. Verificar: reexportar `networks/mcpTest.mcn` y confirmar que aparece el XML
   intermedio en `networks/export/mcpTest.xml` (+ carpeta `_runtimeBinary`).

### Opción B — probar si el export funciona en GUI real (no headless)
- Abrir Connect a mano (`! "C:\Program Files (x86)\NaturalMotion\morphemeConnect 3.6.2\bin\morphemeConnect.exe"`),
  abrir el `.mcp`/`.mcn` y File → Export. Si en GUI **sí** exporta, confirma que el
  bloqueo es solo del modo command-line/headless y refuerza la Opción A.
  (La memoria dice que la Connect del user "solo deja procesar como XML" → probablemente
  la GUI sí exporta.)

### Paso final (común a A y B) — compilar el XML → `.nmb`
Una vez tengamos el `mcpTest.xml` intermedio:
```
"C:\Program Files (x86)\NaturalMotion\morphemeConnect 3.6.2\bin\morphemeAssetCompiler_target_pc.exe" ^
  -asset <mcpTest.xml> -baseDir <networks> -outputDir <networks\export> ^
  -outputFileName mcpTest -cacheDir <tmp>
```
(euphoria → usar `bin\euphoria_release\morphemeAssetCompiler_target_LE32.exe` +
`-plugin acPluginPhysX3_target_pc.dll`). Confirmar flags exactos con `-help` o
`ACOptions.cpp` del SDK. Recordar que cargar el `.nmb` en el engine requiere el
rebuild sin `MORPHEME_CONNECT_362` — ver memoria `morpheme-connect-362-define`.

## Notas / gotchas ya aprendidos (no repetir investigación)
- Datatype de control param en `create("ControlParameter", "float", ...)` va en
  **minúscula** ("Float" devuelve nil).
- Guardar a ruta: `mcn.saveAs(path)` (no `mcn.save(path)`, que da error).
- `setDefaultState(smPath, statePath)` (2 args).
- `ls(path)` devuelve vacío para contenedores de nodos — no sirve para verificar.
- Rutas de takes: `$(RootDir)\...` con backslashes.
- El árbol de assets `MaleCharacter` de los networks Euphoria del user NO está en
  disco → esos takes reales no resolverían aunque el export funcione.

## Referencias
- Memoria: `mcn-export-nmb-pipeline`, `mcp-connect-server`, `morpheme-connect-362-define`,
  `euphoria-network-authoring`, `fred-rig-pipeline`.
- Networks Euphoria de ejemplo del user: `C:\Users\admcc\Downloads\EuphoriaNetwork.mcn`,
  `C:\Users\admcc\Downloads\UltimateEuphoriaNetworkGetUp.mcn`.
