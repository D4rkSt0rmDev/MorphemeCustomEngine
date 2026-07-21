# Siguientes Pasos - Custom Engine (Morpheme + PhysX 3)

> **OBSOLETO (2026-07-12):** este documento describe el estado inicial del proyecto (stubs).
> El estado actual, la bitácora de avances y la hoja de ruta viven en **[PROGRESO.md](PROGRESO.md)**.

Este documento contiene un registro de dónde se dejó el trabajo y proporciona un **prompt listo para usar** si deseas continuar el desarrollo de este motor con otro agente de IA o en una nueva sesión.

---

## Estado Actual del Motor
- **Estructura Creada:** Se generó la estructura de carpetas (`include/`, `src/`) y el sistema de compilación base (`CMakeLists.txt`).
- **Arquitectura Base (Stubs):** 
  - `Engine`: Clase principal que orquesta la inicialización y apagado.
  - `GameLoop`: Bucle con control temporal (`dt`) que gestiona el orden crítico: Input -> Morpheme -> PhysX -> Post-Morpheme -> Render.
  - `PhysXSystem`: Esqueleto para inicializar `PxFoundation`, `PxPhysics` y la escena física.
  - `MorphemeSystem`: Esqueleto para inicializar `MR::Manager`, `Euphoria` y conectarlo a la escena de PhysX.
  - `RenderSystem`: Capa reservada para implementar la ventana (ej. GLFW) y el dibujado (OpenGL/DirectX).

---

## Prompt para Continuar el Trabajo

Puedes copiar el siguiente texto para indicarle a un agente cómo seguir:

> **Actúa como un Arquitecto de Motores Gráficos en C++ (Game Engine Architect).**
> 
> En este proyecto (`C:\Users\admcc\MorphemeCustomEngine`), he iniciado el desarrollo de un motor gráfico personalizado que integra NaturalMotion Morpheme 5.2, Euphoria y NVIDIA PhysX 3.4. 
> 
> Ya he creado la estructura base y los esqueletos de las clases `Engine`, `GameLoop`, `PhysXSystem`, `MorphemeSystem` y `RenderSystem`. Los archivos actualmente contienen "stubs" comentados (esbozos lógicos) sobre cómo hacer las llamadas de inicialización y sincronización en el bucle principal.
> 
> **Tu objetivo ahora es implementar funcionalmente la Fase 1:**
> 
> 1.  **Configuración del Build System:** Actualiza el archivo `CMakeLists.txt` para encontrar y enlazar correctamente las librerías dinámicas/estáticas de PhysX 3.4 y Morpheme Runtime 5.2 asumiendo que están instaladas localmente en rutas relativas (o ayúdame a configurarlas).
> 2.  **Inicialización Real de PhysX 3:** Abre `PhysXSystem.cpp`, remueve los comentarios y haz funcional el código de inicialización de PhysX (PxFoundation, PxPhysics, y crear un PxScene con gravedad). Asegúrate de manejar los callbacks de error y allocator.
> 3.  **Renderizado Base (Ventana):** Abre `RenderSystem.cpp` e implementa la creación de una ventana usando GLFW3 y un contexto básico de OpenGL.
> 4.  **Carga de Assets de Animación:** Crea una nueva clase en `MorphemeSystem` encargada de leer un archivo binario exportado `.nmb` (Network Definition) desde disco utilizando las utilidades `MR::Manager`, y de instanciar un `MR::Network` para un personaje que pueda usarse en el `GameLoop`.
> 
> Empieza analizando los archivos actuales en `src/` y `include/` y proponme los cambios línea por línea para lograr un `Engine` que compile, levante una ventana negra y ejecute PhysX sin crashear.
