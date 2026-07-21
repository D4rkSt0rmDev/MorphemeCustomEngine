# Exportador standalone `.mcn` → `.nmb` — estado (2026-07-13)

Sub-proyecto para poder **exportar redes propias a `.nmb`** que el motor (runtime morpheme 5.2)
cargue, **sin necesitar euphoriaConnect 5.x** (que no está instalado; solo hay morphemeConnect
3.6.2, que produce assets 3.6.2 incompatibles con el runtime 5.2).

Decisión del usuario: **exportador standalone en C++** (no ir a 3.6.2, no depender de Connect 5.x).
Prioridad: **redes de animación propias desde cero** (state machines, blends, control params);
euphoria/físicas después.

---

## Arquitectura (2 etapas)

```
.mcn (NMDatabase2)                         [Stage 1: tools/mcn2nmb]
   |  parsear + mapear nodos -> ME::NetworkDefExport (lib morphemeExport del SDK)
   v
XML intermedio ME (<NetworkDefinition>)    [Stage 2: asset compiler del SDK 5.2]
   |  morphemeAssetCompiler_target_LE32.exe
   v
.nmb (5.2)  ->  carga en el motor actual, SIN recompilarlo
```

---

## Estado por etapa

### Stage 2 — asset compiler del SDK 5.2: ✅ COMPILADO Y FUNCIONAL
- Exe: `C:\Users\admcc\NaturalMotion-MorphemeRuntime-5.2-vs2022\bin\win32\vs17.0\morphemeAssetCompiler_target_LE32.exe`
- Solución: `...\morpheme\tools\assetCompiler\morphemeAssetCompiler_NoPhysics_WIN32.sln`
  (config **`Target LE32 Release`** / plataforma **Win32**). Falta compilar la variante
  **euphoria** (`euphoriaAssetCompiler_WIN32.sln`) para redes con físicas/euphoria.
- Gotchas de build (ver memoria `sdk-asset-compiler-build.md`):
  - Inyectar `UniversalCRTSdkDir`/`UCRTContentRoot`/`WindowsSdkDir` = `C:\Program Files (x86)\Windows Kits\10\`
    y usar **MSBuild de 32 bits** + `/p:WindowsTargetPlatformVersion=10.0.26100.0` (SDK roto en registro).
  - Espejar libs entre `lib\win32\vs9.0` ↔ `vs17.0` (los proyectos mezclan ambas rutas).
  - Copiar `acCore_target_LE32.dll` + NMTinyXML/NMTL/XMD.dll junto al exe.
- Uso: `morphemeAssetCompiler_target_LE32.exe -asset <ME.xml> -basedir <dir> -cacheDir <dir> -outputdir <dir> [-logFile f -errFile f]`

### Stage 1 — convertidor `mcn2nmb`: 🟡 SCAFFOLD FUNCIONAL
- Carpeta: `tools/mcn2nmb/` (`main.cpp`, `build.bat`, `mcn2nmb.exe`, DLLs del SDK copiadas).
- **HITO logrado:** enlaza `morphemeExport.lib` del SDK y emite ME XML con **bytes idénticos
  a los que produce Connect** (float 1.0 → `00,00,80,3f,`). El encoding es correcto por
  construcción (lo hace la librería del SDK).
- API usada: `ME::ExportFactoryXML` → `createNetworkDef(guid, L"name", L"dest.xml")` →
  `createNode(networkID, typeID, downstreamParentID, mult, name, persistent)` →
  `getDataBlock()->writeFloat/writeBool/writeInt/writeAnimationId(valor, "NombreAtributo")` →
  `setRootNodeNetworkID(id)` → `net->write()`.
- Gotchas de build (en `build.bat`): include `common/NMPlatform/include/NMPlatform/win32`
  (NMHost.h); proveer stub `NMThrowError(const char*,int,const char*,...)` (morphemeExport se
  compiló con `NM_ENABLE_EXCEPTIONS`, NMPlatform.lib sin → símbolo sin resolver); copiar DLLs
  del SDK junto al exe (si no: `0xC0000135 DLL not found`).
- Hoy genera una red **mínima hardcodeada** (Network + ControlParameter + AnimWithEvents).

---

## typeIDs de nodo (estables entre 3.6.2 y 5.2)
`9`=Network · `20`=ControlParameter(float) · `104`=AnimWithEvents · `161`=Retarget · `162`=ScaleCharacter.
Referencia de datablocks: `networks/export/preview_capture_20260713/currentRunNetwork.xml`
(ME XML real producido por Connect) y los scripts `lua_scripts/manifest/nodes/**` del SDK.

## Lo que FALTA para el primer `.nmb` cargable
1. **Parsear el `.mcn` real** (NMDatabase2 XML) y recorrer el grafo.
2. **Mapear tipos de nodo** de una red anim: StateMachine + estados, Transit + condiciones,
   ControlParameter, BlendTree, AnimWithEvents (hecho).
3. **AnimationLibrary** (mapa AnimId→take/.xmd) + **referencia al rig** + estructura de red
   válida (raíz = StateMachine, no un AnimWithEvents suelto).
4. Correr por el AC → `.nmb` → cargar en el motor.

## Hallazgos clave descartando caminos
- `mcn.export` (headless de Connect 3.6.2) está **roto a nivel nativo** — falla hasta en una red
  trivial recién creada. Callejón sin salida definitivo.
- El parche de licencia de `morphemeConnectCore.dll` (`mcConnectBridge.exe`) resultó
  **innecesario** (no era gate de licencia).
- Alimentar XML ME **3.6.2 crudo** al AC 5.2 llega al ~90% y **crashea** (access violation) al
  construir el network def → por eso el convertidor genera XML propio, no recicla el de Connect.

## Cómo retomar
Editar `tools/mcn2nmb/main.cpp` para (a) leer un `.mcn` y (b) añadir StateMachine/Transit/
AnimationLibrary/rig. Compilar con `tools/mcn2nmb/build.bat`. Probar con:
`morphemeAssetCompiler_target_LE32.exe -asset <xml generado> -basedir networks -cacheDir ... -outputdir ...`
y cargar el `.nmb` en el motor.
