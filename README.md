# MorphemeCustomEngine

Motor propio en C++ para experimentar con **personajes procedurales de cuerpo completo**: un
ragdoll activo que se mantiene de pie, da pasos, se protege de impactos y se levanta del suelo,
todo por simulación física — sin animación que lo conduzca.

Consta de dos piezas:

- **CustomEngine** — el motor: **NVIDIA PhysX 3.4**, renderer OpenGL (GLFW + Dear ImGui),
  editor de niveles integrado con gizmo 3D, importador de FBX (malla + esqueleto + pesos de
  skin) y de PhysicsAssets de Unreal (`.t3d`).
- **epinephrine** — la librería de comportamiento (`epinephrine/`, estática, **sin dependencias
  externas**): una red de behaviours (balance, stepping, brace, shield, reach, freefall,
  writhe, look…) inspirada en la arquitectura de un stack Euphoria, reimplementada desde cero.
  No enlaza ni requiere el SDK de Morpheme.

> **Sobre el nombre**: el repositorio nació como banco de pruebas del runtime de Morpheme y
> conserva el nombre. El motor actual **no depende de Morpheme ni de Euphoria**; lo que queda de
> aquella vía está en `networks/` y `tools/mcn2nmb/` (pipeline de export `.mcn` → `.nmb`,
> bloqueado por licencia — ver `networks/TODO_export_nmb.md`).

---

## Estado

Compila, arranca y corre estable a 60 Hz.

- Dos rigs: **Fred** (autorado a mano) y **AnimMan** (esqueleto del FBX + `PhysicsAsset` de
  Unreal, 20 partes simuladas de 68 huesos).
- Balance activo verificado con empujones crecientes: AnimMan aguanta `CE_PUSH` hasta 3.0
  (falla a 3.5), Fred hasta 2.5. Un ragdoll pasivo cae y se duerme correctamente.
- La **malla skinneada se renderiza** posada por el rig físico (skinning lineal en CPU) en la
  vía `CE_ANIMMAN_EPH`; `CE_SHOW_SHAPES=1` devuelve la vista de cápsulas de colisión.
- Baterías de auto-test para hazard / shield / reach (PASS) y para freefall / get-up
  (aún FAIL, ver `EPH_NEXT_SESSION.md`).

La bitácora completa y el detalle técnico están en **`PROGRESO.md`**; el handoff de la sesión
en curso, en **`EPH_NEXT_SESSION.md`**.

---

## Requisitos

- Windows + Visual Studio 2022 (toolset **x86 / Win32** — las libs de PhysX son de 32 bits).
- CMake ≥ 3.18.
- **PhysX 3.4** compilado desde fuentes (`vc14win32`, Release, `/MD`). La ruta está fijada en
  `CMakeLists.txt` (`PHYSX_ROOT`, actualmente `C:/Users/admcc/PhysX-3.4`): ajústala a tu copia.

GLFW 3.3.8, Dear ImGui 1.90.9, ImGuizmo y ufbx 0.23.0 se descargan solos vía `FetchContent`.

## Compilar y ejecutar

```sh
cmake --preset win32                 # configurar (SIEMPRE con el preset, ver nota abajo)
cmake --build --preset win32-release
build\Release\CustomEngine.exe
```

El post-build copia las DLLs de PhysX y la carpeta `assets/` junto al ejecutable.

> **Nota de entorno**: en la máquina de desarrollo el MSBuild de 64 bits no resuelve el Windows
> SDK (clave de registro `KitsRoot10` rota). El preset `win32` inyecta las rutas correctas; si
> compilas a mano, usa el `MSBuild.exe` de 32 bits.

## Controles

| Entrada | Acción |
|---|---|
| `W` `A` `S` `D` | Mover cámara |
| `Q` / `E` | Bajar / subir cámara |
| Click derecho | Mirar |
| `Shift` | Movimiento rápido (x4) |

Modos de mouse: **Seleccionar** (click en un objeto → gizmo), **Disparar** (impulso en el punto
de impacto), **Agarrar** (arrastra el ragdoll o props con un resorte amortiguado).

---

## Estructura

| Ruta | Contenido |
|---|---|
| `src/`, `include/` | El motor: `Engine`, `GameLoop`, `RenderSystem`, `PhysXSystem`, `Level`/`LevelEditor`, `FbxImporter`, `SkinnedMesh`, `T3DPhysicsAsset`, `AnimManRig`, `GetUpController`, `EphCharacterSystem` y el stack nativo antiguo (`Native*`). |
| `epinephrine/include`, `epinephrine/src` | La librería de behaviours: `behaviours/` (red y comportamientos), `core/`, `math/`, `rig/`, `HumanoidCharacterDef`. |
| `epinephrine/tests/` | Smoke tests independientes (`eph_math_smoke`, `eph_framework_smoke`). |
| `assets/` | `AnimMan.FBX` y `AnimMan_PhysicsAsset.T3D`. |
| `networks/`, `tools/` | Restos de la vía Morpheme: proyecto `.mcn`, rigs y el conversor `mcn2nmb` (bloqueado por licencia). |

**Bucle**: paso fijo a 60 Hz para la simulación (behaviours → PhysX), render desacoplado a
vsync.

---

## Hooks de diagnóstico (variables de entorno)

El ejecutable expone medio centenar de hooks `CE_*` para tests y barridos de parámetros sin
recompilar. Los principales:

| Variable | Efecto |
|---|---|
| `CE_ANIMMAN_EPH=1` | Usa el rig AnimMan (FBX + `.t3d`) como personaje principal, con la malla skinneada. |
| `CE_USE_NATIVE=1` | Corre el stack de behaviours nativo antiguo en vez de epinephrine. |
| `CE_SHOW_SHAPES=1` | Dibuja también las cápsulas de colisión (o el checkbox *"Ver capsulas de fisica"*). |
| `CE_BALANCE_TEST=1` | Auto-test: empuja al personaje dos veces, informa cada segundo y sale con veredicto PASS/FAIL. |
| `CE_PUSH=<f>` / `CE_PUSH_DIR=<grados>` | Escala de los empujones (1.0 por defecto) y su dirección en el plano. |
| `CE_HAZARD_TEST`, `CE_SHIELD_TEST`, `CE_REACH_TEST`, `CE_FREEFALL_TEST`, `CE_GETUP_TEST` | Baterías por subsistema (requieren `CE_BALANCE_TEST=1` para el temporizado y la salida). |
| `CE_CAM_FOLLOW=1` (+ `CE_CAM_YAW/PITCH/DIST`) | Cámara que orbita al personaje. |
| `CE_SCREENSHOT_FRAME=600,620` o `600:14:10` | Vuelca un `shot_<frame>.bmp` por frame (lista o `primero:paso:cuenta`). |
| `CE_FBX_TEST=1` / `CE_FBX_PATH=<file>` | Importa esqueleto y clips de un FBX y los dibuja al lado del personaje. |
| `CE_DEBUG_EPH`, `CE_ANIMMAN_DEBUG`, `CE_FBX_DEBUG` | Trazas por subsistema. |

> **Cuidado con la métrica de balance**: el veredicto PASS/FAIL de *una sola* corrida no mide
> nada cerca del límite — un 0.4% de cambio en un parámetro puede voltearlo, y no es monótono ni
> en la magnitud del empujón ni en el parámetro. La medida útil es la **tasa de aciertos sobre
> varias direcciones** (`CE_PUSH_DIR`). Detalle en `EPH_NEXT_SESSION.md`.

---

## Documentación

- **`PROGRESO.md`** — bitácora completa, arquitectura, bugs conocidos y hoja de ruta.
- **`EPH_NEXT_SESSION.md`** — estado y siguientes pasos de epinephrine.
- `networks/TODO_export_nmb.md`, `tools/mcn2nmb/ESTADO.md` — estado de la vía Morpheme.
