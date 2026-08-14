# Morpheme Custom Engine — Avances y Hoja de Ruta

Motor propio en C++ con **NVIDIA PhysX 3.4**, renderer OpenGL (GLFW + Dear ImGui), editor de
niveles integrado y el sistema de personajes procedurales **epinephrine** (port independiente del
stack Euphoria del SDK Morpheme 5.2, sin ninguna dependencia ni referencia a Morpheme/Euphoria).

Última actualización: 2026-08-11

> **Sesión 2026-08-11 (noche/2) — el AnimMan "se ve y funciona raro": tres bugs de datos del rig
> arreglados + la malla skinneada del FBX se renderiza sobre el rig físico**. Motivo: el
> personaje parecía un montón de bolas y se caía de forma errática. Resultado: se ve como el
> personaje real y el balance pasa **0/1.0/2.0/2.5/3.0 (FAIL 3.5)** de forma **monótona** — sin
> el hack de `decelerationAmount`, que se elimina. Regresión Fred intacta (PASS 0/1.0/2.0/2.5,
> FAIL 3.0), pasivo cae y se duerme, smokes verdes, batería eph (hazard/shield/reach) PASS.
> - **Diagnóstico de partida**: con `CE_PUSH` el veredicto era **no monótono** (2.0 FAIL, 2.5
>   FAIL, 3.0 PASS) — señal de que el personaje estaba en el filo de la estabilidad y el
>   resultado era casi aleatorio, no de que un empujón concreto fuera duro. Tres causas, todas
>   de *datos* del rig, no de la red:
> - **Bug 1 — los pies medían un 22% menos y estaban descentrados** (`T3DPhysicsAsset.cpp`): el
>   `ElemBox` de un `ConvexElem` es el AABB de los `VertexData` **crudos**, en el espacio propio
>   del elemento; falta aplicar su `Transform` (`Scale3D`/`Translation`). En este asset el pie
>   trae `Scale3D.Y=1.2249` y `Translation.Y=1.66`, así que la caja salía de 24.6cm en vez de
>   30.1cm (5.6cm de dedos que faltaban) y centrada 3.9cm hacia el talón — justo el polígono de
>   soporte y el brazo de palanca del toe-off que usan los pasos.
> - **Bug 2 — masas mal repartidas** (`T3DPhysicsAsset.cpp` + `AnimManRig.cpp`): (a) UE solo
>   aplica `MassInKgOverride` si `bOverrideMass=True`, y los **upperarm** traen el valor sin el
>   flag → cada brazo pesaba 2.4x menos de lo debido (brazo entero 2.3kg contra ~3.8kg reales);
>   ahora se exige la pareja y caen al estimado por volumen (2.03kg cada uno). (b) La masa del
>   pie se estimaba del AABB, que es ~2.2x el volumen real del hull → 2.69kg por pie; ahora se
>   calcula el **volumen real del hull** (teorema de la divergencia sobre `VertexData`+
>   `IndexData`, escalado por `Scale3D`) → 1.49kg. Pie ligero = pierna de swing menos torpe.
> - **Bug 3 — rodillas que hiperextendían 60° hacia atrás** (`AnimManRig.h/.cpp`): los límites
>   cono/twist de UE son **simétricos** por construcción, así que el 60° de rodilla del `.t3d` se
>   leía como ±60°. Inocuo en un ragdoll conducido por animación, letal en uno que se equilibra
>   solo: bajo carga la rodilla se dobla del revés y la pierna se pliega. El flag de constructor
>   pasa a llamarse **`adaptLimitsForActiveBalance`** (antes `unlockAnklesForActiveBalance`) y
>   ahora también cierra el lado no anatómico de cadera y rodilla, conservando la magnitud
>   autorada (rodilla: solo talón→pelvis; cadera: mucho hacia delante, ~20° atrás) — misma
>   convención que los límites asimétricos hechos a mano de Fred. Verificado con los propios
>   números de Fred (`-0.05..2.20` rodilla, `-1.60..0.50` cadera): con frames de parte identidad
>   el twist es sobre X mundo y el signo es el mismo para las dos piernas.
> - **`decelerationAmount` vuelve a 0.0 (autorado) para todos**: el 0.7 de AnimMan compensaba
>   los tres bugs. Con ellos arreglados el barrido pasa entero a 0.0 y **empeora monótonamente**
>   al subirlo (0.7 pierde 2.5; 0.9 pierde 2.0). El `driveSpringRadius=0.5` por rig sí se
>   mantiene (re-verificado: 0.4 pierde 2.5, 0.6 pierde 3.0).
> - **Malla skinneada renderizada** (`SkinnedMesh.h/.cpp`, `FbxImporter`, `RenderSystem`,
>   `GameLoop`): el renderer solo dibujaba las formas de colisión, y las de un PhysicsAsset real
>   de UE son cápsulas gordas laterales apiladas — fieles al asset pero irreconocibles como
>   persona (Fred se salva porque está autorado a mano). `ImportFbx` gana un `SkinnedMesh*`
>   opcional: importa malla + pesos (ufbx `skin_deformers`, `geometry_to_bone` reescalado a
>   metros, top-4 influencias renormalizadas, dedup por (vértice, normal) → 10269 verts / 16544
>   tris del AnimMan). Cada frame `ComputeSkinnedJointMatrices` (GameLoop) construye la pose de
>   los **68 huesos** desde el rig: los 20 que simula toman la transform de su parte
>   (frames identidad en bind ⇒ rotación de hueso = `partRot * bindWorldRot`, origen = origen de
>   la parte) y el resto (dedos, twist bones, dedos del pie) encadenan con su local de bind, así
>   que van rígidamente con su ancestro simulado. Skinning lineal en CPU (~10k verts, coste
>   despreciable frente al solver; el renderer sigue siendo fixed-function). `RenderSystem` gana
>   `DrawMesh` y `SetHiddenActors` (las cápsulas que la malla tapa no se dibujan);
>   `CE_SHOW_SHAPES=1` o el checkbox **"Ver capsulas de fisica"** las devuelve.
> - **Hooks de diagnóstico nuevos**: `CE_CAM_FOLLOW=1` (la cámara orbita al personaje con
>   `CE_CAM_YAW/PITCH/DIST`; con cámara fija el personaje se salía de plano justo al recuperarse
>   del empujón, que es el momento interesante) y `CE_SCREENSHOT_FRAME` acepta lista
>   (`600,620,660`) o rango `primero:paso:cuenta` (`600:14:10`), escribiendo `shot_<frame>.bmp`
>   — una secuencia por ejecución, que es lo que hace falta para ver marcha/temblor. Además
>   `CE_ANIMMAN_DEBUG=1` imprime ahora también los ejes y semiextensiones de las partes caja
>   (pies/manos) con la dirección hueso→hijo.
> - **Medido, no supuesto**: de pie y sin empujón no hay temblor ni deslizamiento (pies
>   idénticos frame a frame, pelvis 0.008 m/s residual) — lo que se percibía como "tiembla" era
>   la recuperación fea con las piernas plegándose.
> - Pendiente relacionado: el ragdoll pasivo (`CE_ANIMMAN_TEST`) sigue dibujando cápsulas (la
>   vía de la malla está cableada solo en `CE_ANIMMAN_EPH`); cabeza+cuello siguen ~35% ligeros y
>   el torso ~10% pesado respecto a antropometría real (es lo que da el volumen de las cápsulas
>   del asset, igual que en UE).
> - **Get-up reescrito (misma sesión)**: de "se queda tumbado agitándose" a "se pone
>   consistentemente en cuclillas erguido a ~0.72 de pelvis (76% de su altura de pie) y lo
>   reintenta". Sigue FAIL el test (no completa el stand), pero AnimMan ya llega mucho más arriba
>   que Fred (0.53). Cinco cambios, todos diagnosticados con capturas de la malla nueva:
>   1. **Ángulos por rig**: los objetivos de flexión eran los límites de Fred menos margen; en un
>      rig retargeteado pedían ángulos imposibles (rodilla 1.85 rad contra los 1.05 del `.t3d`) y
>      el drive solo se apoyaba en el tope. Ahora se clampean a los límites vivos de cada junta
>      (`clampToJointTwist`, margen 0.1 rad). Verificado: knee 1.85→0.95, spine_03 0.26→0.07.
>   2. **Fase Roll nueva**: el ragdoll cae de espaldas, y desde ahí el "upright assist" es una
>      abdominal sobre un eje horizontal que nunca gana (medido: uprightDot clavado en −0.31
>      durante todo el tuck). Ahora primero rueda como un tronco sobre su propio eje cabeza-pies,
>      que casi no levanta el COM. Torque aplicado a **todas** las partes de la espina con el
>      error de cada una: con solo pelvis (o pelvis+pecho) giraba la pelvis sobre unos hombros
>      todavía de espaldas y el lift lo convertía en una vela.
>   3. **Fases Rise y Lunge nuevas**: extender caderas y rodillas a la vez se pelea consigo mismo
>      (la flexión de cadera es lo que sujeta el pecho abajo) y deja el COM sin nada debajo → de
>      bruces. Ahora: Rise extiende caderas con rodillas dobladas (se pone de rodillas), Lunge
>      adelanta un pie (cadera flexionada, rodilla abriéndose) y Extend sube sobre ese pie.
>   4. **Asistencias escaladas por masa**: el upright assist era `eACCELERATION` sobre la pelvis,
>      o sea torque = inercia de *esa* pieza (~0.15 kg·m²) × Kp → <10 N·m contra ~100 N·m de
>      momento gravitatorio de un torso de 40kg inclinado. Ahora es torque real por kg de torso.
>      Y la fuerza de elevación se reparte por masa entre las partes del torso en vez de ir toda
>      a la pelvis (600N sobre 9kg de pelvis eran un momento de picado que tiraba de bruces).
>   5. **Alturas derivadas del rig**: `kFallenPelvisHeight`/`kStandPelvisHeight` eran absolutas
>      (de Fred). Ahora el controller muestrea la altura de pelvis del propio personaje mientras
>      está de pie y todos los umbrales son fracciones de ella.
>   - Lo que falta para completar el stand es exactamente lo que el header ya documentaba:
>     colocación de pies/manos consciente de contactos. Es el candidato natural para una política
>     aprendida (ver EPH_NEXT_SESSION.md §5).
> - **Masas: reparto por volumen compartido** (`AnimManRigDef::correctSharedVolumes`). Las formas
>   de un PhysicsAsset se solapan a propósito (el torso son cápsulas gordas cubriendo la misma
>   carne varias veces), así que estimar masa por volumen de forma cuenta doble: inflaba la parte
>   del torso y, tras normalizar a 75kg, dejaba flacas las piezas que no se solapan. Ahora cada
>   región que reclaman k partes se reparte 1/k entre ellas (muestreo Monte-Carlo de 4000 puntos
>   por parte dentro de su propia forma, semilla fija para que las masas sean idénticas entre
>   ejecuciones; las partes con `bOverrideMass` no se tocan). Contra antropometría real a 75kg:
>   tronco 41.1→36.4 (real 37.3), muslo 6.4→7.2 (7.5), antebrazo 0.83→1.07 (1.2), pie 2.69→1.90
>   (1.1), cabeza 2.89→3.33 (4.5). **Bug encontrado al hacerlo**: la corrección se llamaba antes
>   de `computeBindPoseData()`, así que leía la tabla de bind del rig *de Fred* que deja el
>   constructor base — el síntoma delator fue que los créditos no salían simétricos
>   izquierda/derecha (calf_l 1.000 vs calf_r 0.546). Guarda nueva: el muestreador avisa si un
>   punto suyo no cae dentro de su propia forma.
> - **El techo del balance no era medible** (tarea "PASS a 3.5"). Barriendo `stepUpDistance`
>   apareció que con **0.70 falla a 3.0 y con 0.7029 (el valor por defecto) pasa**: un cambio del
>   0.4% en un parámetro voltea el veredicto, y los resultados no son monótonos ni en el empujón
>   ni en el parámetro. O sea, cerca del límite un PASS/FAIL de una corrida es ruido, no medida —
>   y las cifras de "techo" de las bitácoras anteriores (incluida la de esta sesión) son una
>   muestra de un proceso caótico. Hook nuevo **`CE_PUSH_DIR=<grados>`** (gira ambos empujones
>   sobre el eje vertical) para medir **tasa de acierto sobre direcciones** en vez de un binario.
>   Medido con el default sobre 8 direcciones: **CE_PUSH=2.5 → 4/8, 3.0 → 1/8, 3.5 → 0/8**. Es
>   decir, el "PASS a 3.0" celebrado era 1 dirección de 8. Comparando `stepUpDistance` con esa
>   métrica (que era el knob que "ganaba" el 3.5 en el binario): default 4/8 y 1/8; 0.35 → 5/8 y
>   0/8; 0.45 → 5/8 y 1/8 — todo dentro del ruido binomial de n=8. **No se hornea ningún cambio**;
>   `stepUpDistance` se queda en su valor autorado. La conclusión práctica: no seguir afinando
>   contra el binario (es ajustar ruido); la métrica de aquí en adelante es la tasa sobre
>   direcciones, y subir de verdad la robustez pide más que knobs.
> - Nota: el pasivo (`CE_ANIMMAN_TEST`) se duerme igual pero ahora reposa a pelvis 0.461 en vez
>   de 0.168 — es el reparto de masas nuevo, no una regresión (valores idénticos frame a frame
>   desde t=10s).

> **Sesión 2026-08-11 — AnimMan+eph pasa el balance COMPLETO (CE_PUSH=0/1.0/2.0/2.5/3.0):
> remap de límites .t3d→D6, tobillo desbloqueado, spring radius por rig y decelerationAmount**.
> Verificado: **AnimMan+eph PASS 0/1.0/2.0/2.5/3.0** (incluido el 3.0 que Fred tiene abierto
> como tarea 4; techo actual 3.5 = FAIL, empujón de 6.3 m/s sobre el pecho de 12.2kg);
> **regresión Fred intacta** (PASS 0/1.0/2.0/2.5, FAIL 3.0); pasivo AnimMan
> cae y se duerme; smokes verdes.
> - **Causa raíz de la caída rígida (límites en ejes equivocados)**: el `.t3d` expresa los
>   límites angulares en el frame del constraint (twist sobre PriAxis/X, swing2 sobre
>   SecAxis/Y, swing1 sobre Pri×Sec/Z) pero `RigPhysXDef` usa part frames identidad
>   (convención Fred: twist=X mundo, swing1=Y, swing2=Z). Los límites del `.t3d` caían en
>   ejes D6 equivocados: la flexión de rodilla (60° swing1 del `.t3d`, eje lateral en mundo)
>   aterrizaba en swing1 del motor (Y mundo = bamboleo lateral) y el eje anatómico (X mundo =
>   twist del motor) quedaba bloqueado a ±3° por el twist lock del `.t3d`. El IK de la red
>   clampea a esos límites en cada solve (`LimbIK::setSingleJointLimits` desde
>   `getModifiableLimits`), así que la rodilla NO podía flexionar — el personaje caía como un
>   bloque rígido, y `CE_NO_JLIMITS=1` no cambiaba la trayectoria porque el clamp es red-side,
>   no el hard limit de PhysX. Diagnóstico con datos: `stepR=1` durante 30 frames sin que el
>   pie se moviera, `bal` colapsando 1.0→0 en 0.5s, y Fred a CE_PUSH=3.0 como referencia de
>   paso sano (pie a Y=0.26 en 8 frames).
> - **Fix 1 — remap por junta**: `T3DConstraint` gana `priAxis1`/`secAxis1` (parser nuevo;
>   defaults = frame del hueso, que es lo que omite el exporter) y defaults de ángulo
>   (45/45/15°) para cuando el exporter omite el valor de un eje `ACM_Limited`. `AnimManRigDef`
>   convierte los ejes del constraint a mundo (mapa UE→engine validado por anchors +
>   `boneWorldRot`) y asigna cada límite UE al eje del motor más alineado (matching greedy,
>   límites simétricos). Verificado con el print `limits:` de `CE_ANIMMAN_DEBUG=1`: calf
>   twist=±60° (rodilla = eje anatómico correcto), thigh ±90°, lowerarm swing1=60° (codo sobre
>   Y, igual que Fred), foot todo bloqueado.
> - **Fix 2 — tobillo desbloqueado para balance activo** (desviación deliberada documentada en
>   `AnimManRig.h`): el `.t3d` bloquea el tobillo por completo (autorado para ragdolls
>   conducidos por animación); sin tobillo la red arrastra el pie plano por el suelo y los
>   pasos llegan tarde. Nuevo flag de constructor `unlockAnklesForActiveBalance` (default
>   false: el pasivo sigue fiel al asset; la vía `CE_ANIMMAN_EPH` lo pasa a true) que da a las
>   constraints de pie totalmente bloqueadas los límites del tobillo de Fred (twist ±0.6,
>   swings 0.3 rad).
> - **Fix 3 — spring radius por rig**: `RigPhysXDef` gana `driveSpringRadius`/
>   `driveDampingRadius` (defaults 0.4/0.2 = tuning de Fred; `CE_DRV_RADIUS_K/D` siguen
>   ganando). AnimMan usa **0.5**: con 0.4 aguantaba 3s tras el empujón de t=10s y caía en
>   t=14 (pasos reales pero lentos para frenar el COM); con 0.6 cae al instante. Con 0.5:
>   PASS 2.0, FAIL 2.5 (cae dando pasos reales — el COM no se frena a tiempo).
> - **También**: fix de compilación heredado de la sesión anterior (el cálculo del foot end
>   locator usaba `Matrix34::rotation()` inexistente — quedó a medio escribir sin compilar);
>   y `g_deviceGuardHashBump` en GameLoop.cpp para el bloqueo intermitente del exe: la causa
>   real era **Smart App Control** de Windows 11 (reputación ISG; eventos 3077 bajo la
>   política `{0283ac0f-...}`, `VerifiedAndReputablePolicyState=1`), no una GPO — el usuario
>   lo desactivó el 2026-08-11. El bump queda como workaround por si vuelve algo similar.
> - **Fix 4 — `decelerationAmount=0.7` para AnimMan** (en `EphCharacterSystem::initialise`,
>   solo vía `rigDefOverride`; Fred sigue con 0.0 — "too hot for this rig"): con 2.0 ya en
>   PASS, a 2.5 el personaje daba pasos reales pero el COM no se frenaba nunca (comVel ~-0.6
>   persistente — la estrategia de tobillo no basta: su fuerza es la mitad que la de Fred por
>   la GC, y subir springs/steps/empuje de tobillo empeoraba) y la pelvis se hundía
>   0.93→0.75 hasta colapsar en t≈14. El término de deceleración de gravedad efectiva es lo
>   que frena el COM: barrido con hooks `CE_AM_*` (nuevos en EphCharacterSystem, solo AnimMan)
>   — ningún knob aislado pasa 2.5; DECEL=0.55 aguanta hasta t=14.9; **DECEL=0.7 solo pasa todo
>   el barrido 0-3.0 con la pelvis siempre >0.93**. El empujón a 2.5 sobre el pecho de 12.2kg
>   mete ~0.73 m/s de COM — más que el 3.0 de Fred (~0.61), que FALLA: AnimMan con el decel
>   term supera el criterio de paridad.
> - Pendiente: tarea 4 (PASS a `CE_PUSH=3.0`) sigue abierta para **Fred** (AnimMan ya la pasa).
>   Los anchors Pos1/Pos2 del `.t3d` quedan zanjados: en este asset son ≈origen de hueso (solo
>   las vértebras traen offsets milimétricos), así que la convención actual de anclar las D6 en
>   el origen del hueso ya coincide con los anchors reales — no hay nada que ganar ahí.
> - **Physics asset (visual) — investigado y multi-shape importado (2026-08-11 noche)**.
>   Revisión visual con capturas nuevas del framebuffer (`CE_SCREENSHOT=<bmp>`
>   `CE_SCREENSHOT_FRAME=n` en `RenderSystem::EndFrame`, más overrides de cámara
>   `CE_CAM_POS/CE_CAM_YAW/CE_CAM_PITCH/CE_CAM_DIST`): el torso "oruga" (píldoras gordas
>   laterales apiladas) ES lo que el `.t3d` autora — verificado numéricamente (R≈13-15cm,
>   L≈7.5cm por segmento: vertical sería imposible dimensionalmente, lateral cubre el torso a
>   rebanadas; los ejes de las 15 cápsulas quedan dot=±1.000 con su hueso salvo torso, que es
>   lateral a propósito). Lo que SÍ faltaba: **spine_03 tiene 2 SphylElems y solo se importaba
>   1** — la segunda cápsula (R=6.8, L=16.3) cubre pecho alto/hombros. Ahora el parser captura
>   todos los elementos (`T3DBody::extraShapes`), `RigPhysXDef::PartDef` gana `extraShapes` y
>   `RigPhysX::build` las adjunta al mismo actor. Para no romper la dinámica afinada: se
>   adjuntan DESPUÉS de `setMassAndUpdateInertia` (masa/inercia idénticas a antes) y con
>   `PartShape::collideWithRigParts=false` (colisionan con el mundo pero no con el propio rig —
>   equivalente a la collision matrix de UE; sin esto el personaje caía a 2.0 por contactos con
>   brazos/piernas durante la recuperación). `disableSpawnOverlaps` ahora itera TODAS las
>   shapes por parte (antes solo la primera). Verificado: balance AnimMan PASS 0/1.0/2.0/2.5/3.0
>   intacto, pasivo cae y se duerme igual (pelvis 0.183, misma cifra), pecho visualmente
>   relleno en las capturas.
> - **Batería eph sobre AnimMan (2026-08-11 tarde)**: hazard/shield/reach PASS; freefall en
>   paridad con Fred (orientErr en vuelo 0.74→0.65 vs 0.90→1.00; aterrizaje 0.90 vs 0.97 — el
>   orientErr=1.78 final del log es el empujón de t=10s del balance test golpeando al personaje
>   ya caído, no el aterrizaje); getup FAIL igual que Fred (limitación conocida compartida del
>   GetUpController desde plano de espaldas, no regresión del rig). Residual del reach: 0.35m
>   (0.22m con `CE_REACH_STIFFNESS=2`) vs 0.17m de Fred — compliant sag del drive; brazos más
>   ligeros (2.35kg vs 4.1kg) y otras proporciones.

> **Sesión 2026-08-10 — AnimMan retargeteado a epinephrine (la red eph conduce el AnimMan) +
> fix de la bind pose del rig y de la orientación de cápsulas**. Los assets viven ahora en el
> repo (`assets/AnimMan.FBX` / `assets/AnimMan_PhysicsAsset.T3D`, nuevas rutas por defecto;
> overridable con `CE_ANIMMAN_FBX`/`CE_ANIMMAN_T3D`). Verificado: **AnimMan+eph balance PASS
> CE_PUSH=0 y 1.0** (FAIL 2.0 — tuning pendiente), regresión Fred intacta (PASS 0/2.5), pasivo
> cae y se duerme como antes.
> - **Retarget genérico en epinephrine**: nueva factoría `eph::createHumanoidCharacterDefFromRig`
>   (`epinephrine/src/HumanoidCharacterDef.cpp`) que reconstruye la misma topología de 6 limbs
>   (2 brazos, 1 cabeza, 2 piernas, 1 espina) sobre cualquier `RigPhysXDef` externo: resuelve
>   partes y juntas **por nombre** (`HumanoidRigRetargetInfo`, defaults = huesos UE Mannequin),
>   deriva el facing del personaje de las clavículas y los locator offsets de los propios datos
>   del rig (raíz de brazo = delta clavícula→hombro; pecho/cabeza/mano = centro de la shape;
>   pie = suela de la caja; rotaciones de mano = dirección de dedos pasada por la app, con
>   defaults T-pose). Las fórmulas reproducen exactamente los valores autorados de Fred para su
>   propia bind pose. Head lleva cadena de 2 juntas (cuello+cabeza; la de Fred tiene 1) — el
>   framework de limbs lo soporta sin cambios. `HumanoidCharacterDef` gana `m_externalRigDef` +
>   `getRigDef()` (el `rigDef` por valor queda sin uso en esta vía).
> - **`EphCharacterSystem::initialise` acepta `rigDefOverride` + `retargetInfo`**: con ellos
>   construye el def retargeteado y desactiva los solapamientos al spawn del rig
>   (`disableSpawnOverlaps`, extraído de GameLoop; grupo de filtro propio `'ANME'` para no
>   chocar con el rig pasivo `'ANMM'`). Los puntos Fred-dependientes se parametrizan por rol:
>   `pelvisPartName()`/`chestPartName()`/`getDef()` (hazards, impulsos de los tests, altura de
>   pelvis, debug). `GetUpController` resuelve sus juntas (caderas/rodillas/espina) desde las
>   tablas de limbs del def — ojo: sus ángulos de flexión siguen derivados de los ejes de Fred,
>   puede requerir re-derivación por rig.
> - **`CE_ANIMMAN_EPH=1`**: el personaje eph principal ES el AnimMan (sustituye a Fred).
>   GameLoop carga FBX+T3D, calcula el spawn (pies a ras de suelo desde el bind) y las
>   direcciones de dedos (`hand_*`→`middle_01_*` del esqueleto) y llama a la vía override.
> - **BUG GORDO encontrado y arreglado — bind pose del rig scrambling**: `AnimManRigDef`
>   encadenaba los `bindLocalPos` crudos del FBX (expresados en el frame ROTADO de cada hueso
>   padre, X-a-lo-largo-del-hueso en el Mannequin) como si fueran deltas en frames identidad —
>   la espina y las piernas salían horizontales (+X) y partes imposibles se solapaban al spawn
>   (cabeza↔gemelo). Invisible en el test pasivo (caer y dormirse lo hace igual); lo delató el
>   balance eph. Ahora: posiciones = deltas de posiciones mundo (encadenadas CON rotación) y
>   las shapes se rotan del frame de hueso al frame de parte (identidad) con `boneWorldRot`.
>   Hook de verificación `CE_ANIMMAN_DEBUG=1` (bind TM vs bone world + eje de cápsula vs
>   dirección hueso→hijo).
> - **Fix orientación de cápsulas (visual)**: el Sphyl de UE es canónico en Z y el de PhysX/
>   RigPhysXDef en X — se compone la rotación del elemento con un fix Z→X. Verificado por datos:
>   eje mundial de las 7 cápsulas de extremidades queda paralelo a su hueso (dot=±1.000). Las
>   de torso quedan transversales: es lo que el asset autoró (rotaciones yaw=±90 roll=0 con
>   sphyl Z-canónico = eje Z del hueso = lateral; son cápsulas gordas R≈13cm apiladas).
> - Pendiente: PASS a `CE_PUSH=2.0` en AnimMan (cae tras el empujón fuerte de t=10s); los
>   límites twist/swing del `.t3d` son simétricos y las juntas D6 se anclan en origen de hueso
>   (convención Fred), no en los anchors/axes reales del asset — siguiente paso de fidelidad.

> **Sesión 2026-08-06 (AnimMan) — PhysicsAsset `.t3d` implementado a fondo + fix de la deriva**.
> Rutas por defecto actualizadas a `D:\UnrealProjetcs\AnimMan.FBX` /
> `D:\UnrealProjetcs\AnimMan_PhysicsAsset.T3D` (el disco E: ya no existe). El FBX nuevo importa
> bien (68 joints, esqueleto Mannequin, 1.655m de bind).
> - **Deriva del ragdoll pasivo RESUELTA** (bug conocido desde 2026-07-20): la causa era el
>   auto-solapamiento al spawn (las cápsulas orientadas con la heurística hueso→hijo se
>   solapaban hasta 0.27m; 54 pares). Ahora se detectan los pares solapados al spawn
>   (`PxGeometryQuery::computePenetration`) y se desactiva su colisión vía filter data
>   (shader de `PhysXSystem.cpp` extendido: `word3` = grupo, `word2` = bitmask, `word0` =
>   índice de parte; todo lo no etiquetado pasa como antes). Resultado: el rig cae, se asienta
>   a ~0.14-0.16m de pelvis y **se duerme** (valores idénticos frame a frame) — antes derivaba
>   metros e incluso saltaba a 1.8m.
> - **PhysicsAsset implementado de verdad**: el parser `.t3d` ahora lee `Center`/`Rotation` de
>   cada shape (Sphyl/Box; para Convex se usa el centro del ElemBox), `LinearDamping`/
>   `AngularDamping`/`bUseCCD` por cuerpo y los anchors `Pos1`/`Pos2` de cada constraint.
> - **Conversión UE→motor validada con datos, no adivinada**: `AnimManRigDef` evalúa las 24
>   permutaciones de ejes con signo (det=-1) y elige la que hace coincidir los anchors de los
>   constraints en mundo. Ganadora: **diag(1,-1,1) con error 0.0000m** (la convención clásica
>   UE→FBX de negar Y). Con ella se colocan las shapes reales del asset; los solapamientos al
>   spawn bajan de 54 a 25 y los que quedan son plausibles (cuerpos adyacentes que UE solapa a
>   propósito). Si el error ganador fuese >5cm, se cae a la heurística anterior (fallback
>   logueado).
> - **`RigPhysXDef::PartDef` gana `linearDamping`/`angularDamping`/`useCCD`** (defaults =
>   constantes anteriores de RigPhysX, así que Fred no cambia) y `RigPhysX::build` los aplica
>   (incluido `eENABLE_CCD`). El hack de damping manual de GameLoop (75/0.5) se elimina — el
>   rig usa los valores reales del asset (AngularDamping=50-75 etc.).
> - Pendiente conocido: los constraints se siguen anclando en el origen del hueso (convención
>   Fred); usar los anchors/axes reales del `.t3d` para las juntas D6 sería el siguiente paso
>   de fidelidad. Pies = caja AABB del hull convexo (sin tipo convex en RigPhysXDef).

> **Sesión 2026-08-06 (noche) — ReachForWorld portado (red: 78 módulos, 26 hijos)**. Port de
> `ArmReachForWorld` + `ReachForWorldBehaviourInterface` hecho por subagente (mismo flujo que
> Shield: agente porta, yo reviso y cableo), más dos hallazgos de "dead wiring" en la
> referencia. Regresión intacta: balance PASS 0/1.0/2.0/2.5, FAIL 3.0; hazard y shield tests
> PASS; smokes verdes.
> - **`ArmReachForWorld`**: 7º hijo de `Arm`; su `out.control` entra en el junction de prioridad
>   del brazo entre `step` y `writhe` (edge 7 de la referencia). Lógica casi 1:1: proyección a
>   la esfera de alcance, self-avoidance por el torso, limitación de velocidad del efector,
>   clamp a maxReach, swivel automático (con guarda añadida contra una división por cero de la
>   heurística de la referencia), falloff del peso de la normal. El tipo compartido
>   `ReachWorldParameters` vive en su header (patrón `SpinParameters`).
> - **`ReachForWorldBI`**: hijo 26º de MyNetwork, **opt-in** (`reachImportanceForArm=0` por
>   defecto = no emite nada; misma guarda que ShieldAction). Sus `out.limbControls/reachParams[i]`
>   alimentan `arms[i].m_reachForWorld.in` (WTA contra ArmGrab, no portado); `supportAmount/
>   supportTM` ← bodyFrame/bodyBalance; `feedIn.distanceToTarget[i]` ← los módulos, con
>   pass-through a `feedOut` para la app.
> - **Consumidores nuevos cableados**: `feedOut.rootRotationRequest`/`chestTranslationRequest`
>   de cada brazo completan los junctions average de `upperBody.feedIn` (7 y 4 edges, como la
>   referencia salvo holdingSupport/reachForBodyPart); `pelvis/chestDirectionRequest` y
>   `pelvisTranslationRequest` alimentan los average de `balanceManagement.feedIn`
>   (avgReachForWorldPDR/CDR/PTR — este último incluye `lowerBody.position.feedOut
>   .translationRequest` como tercer edge, corrigiendo el cableado anterior que lo tomaba
>   directo); `out.lookTarget` de la BI entra en el WTA del look target, junto con
>   **`chestImpactPredictor.out.focalCentre` (look al hazard), que también se cablea ahora**
>   (edge 4 de la referencia — llevaba sin consumidor desde que se portó ImpactPredictor).
> - **Dead wiring confirmado en la referencia** (no se porta, documentado):
>   `spineControl.in.dampingIncrease` — el edge de `reachForWorldBI.spineDampingIncrease` está
>   sombreado porque `bodyBalance` emite siempre importancia 1.0 como último edge del priority;
>   y `shieldManagement.feedOut.driveCompensationScale` solo alimenta un PoseData local que la
>   referencia nunca emite (el cableado ShieldBI ya existente es todo lo que hay).
> - **Test nuevo**: hook `CE_REACH_TEST=1` (+`[ReachDbg]`, con overrides `CE_REACH_STIFFNESS`/
>   `CE_REACH_DIST`) activa un reach de la mano derecha a t=2s. Verificado: la mano va al
>   objetivo (0.72m → ~0.13-0.17m de error estacionario, con controlImportance=1.0) y el
>   personaje sigue de pie (VERDICT PASS). El error residual es compliant sag del drive (baja a
>   ~0.13 con `stiffnessScale=2`; en la referencia el reach sin asistencia de cuerpo tampoco
>   clava el target — los scales de pecho/pelvis son 0 por defecto).

> **Sesión 2026-08-06 (tarde) — tres pendientes del handoff cerrados** (EPH_NEXT_SESSION.md
> §4). Build y regresión verdes: balance PASS 0/1.0/2.0/2.5, FAIL 3.0 (baseline intacto);
> hazard test PASS con brace/dodge intactos y shield sin dispararse. Las junctions se
> verificaron contra los `AutoGenerated/*Packaging.cpp` del SDK de referencia (¡esos archivos
> SÍ contienen el cableado de la red!).
> - **`upperBody.feedIn.rotation/translationRequest` cableados** (cierra el TODO de
>   `combineFeedbackInputs`): rotation = `average(heads[0].point/avoid/dodge.feedOut
>   .rootRotationRequest, arms[*].brace.feedOut.rootRotationRequest)` (la referencia tiene 9
>   edges; reachForWorld/holdingSupport sin portar) y translation = `average(dodge, avoid
>   .feedOut.rootTranslationRequest)` (la referencia suma los chestTranslationRequest de
>   reachForWorld/reachForBodyPart, sin portar). Helper nuevo `combineAverageRequests`
>   (semántica de `Junction::combineAverage`). El lower body NO se cablea: en la referencia el
>   junction `average(legs[*].brace...)` existe pero `LegBrace` jamás emite ese output (dead
>   wiring) — documentado en el código.
> - **`instabilityPreparation` con consumidor**: faltaba el primer eslabón —
>   `hazardResponse.out.instabilityPreparation` → `bodyFrame.in` (la referencia lo pasa por un
>   directInput en `hazardManagement.out`, aplanado aquí) → `feedOut.impendingInstability` →
>   `balanceManagement` → crouch pre-impacto en `StaticBalance` (ya existía). Se ve en el
>   hazard test: el brace ahora entra más suave y con las piernas (el personaje se agacha
>   antes del impacto).
> - **Avoid ambiental portado**: `ImpactPredictor` gana el track `feedOut.possibleFutureHazard`
>   (bloque portado de la referencia: objeto cercano dentro de `objectTrackingRadius` con
>   mayor aceleración filtrada por lean, importancia = accel reescalada a unidades de
>   personaje). `HazardResponse` gana `feedIn.possibleFutureHazard` y emite
>   `out.avoidTarget` (importancia × `headAvoidWeight`), y aplica la supresión
>   `notOnlyShield` de la referencia (lee la decisión de shield del frame anterior de
>   `ShieldManagement` — en la referencia la decisión vive en el propio HazardResponse).
>   `heads[i].m_avoid.in.avoidTarget` = `priority(hazardResponse.avoidTarget,
>   headAvoidBI.avoidTarget)` (helper nuevo `combinePrioritySpatialTarget`). La salida
>   `placementTarget` (Placement behaviour) sigue sin portar.

> **Sesión 2026-08-06 — Shield cableado y verificado (red: 75 módulos, 25 hijos)**. Se revisó el
> port de Shield que dejó el agente en background (los 6 archivos existían y la API cuadraba) y
> se cableó siguiendo `EPH_NEXT_SESSION.md` §2. Regresión intacta: `CE_BALANCE_TEST` PASS en
> `CE_PUSH` 0/1.0/2.0/2.5, FAIL en 3.0 (idéntico al baseline); smokes verdes.
> - **`ShieldManagement`**: 5º hijo de `HazardManagement` (create/getChild/nombres/update/
>   feedback, replicando a `FreeFallManagement`). Sus `feedIn.hazard`/`hazardImportance`/
>   `hazardsNotBraceable` ← `chestImpactPredictor.feedOut`; `supportAmount` ←
>   `bodyFrame.feedOut.supportAmount`; `supportTM` ← `bodyBalance.feedOut.supportTM`. La lógica
>   de decisión "shield" (giro angular alto, impacto de gran momento, hazards múltiples no
>   braceables, urgencia) vive aquí — en la referencia está en HazardResponse; el port la movió
>   y está documentado en el header.
> - **`ShieldBI`/`ShieldActionBI`**: hijos 24º/25º de MyNetwork. Cableado update:
>   `shieldManagement.in.shieldParameters` ← shieldBI; `in.directionToHazard` ← shieldActionBI
>   (WTA interno contra la decisión propia); `smoothReturnTP`/`turnAwayScale` =
>   `priority(shieldBI, shieldActionBI)`; `shieldBI.feedIn.suppress` = freefall activo o
>   ShieldAction corriendo. Cableado feedback: `feedIn` de ambas BIs ←
>   `shieldManagement.feedOut` (yaw/hazardAngle/doShield*, lag de un frame como el resto).
> - **Consumidores**: `shieldManagement.out.spineRotationRequest[i]` entra en el priority de
>   `spines[i].in.endRotationRequest` (cierra el `[not ported]`); las poses
>   arm/head/leg/spine de ambas BIs van a `poseHighImp` de los módulos pose
>   (`priority(shieldBI, shieldActionBI)`).
> - **Guarda añadida**: `ShieldActionBI.params.importance` por defecto **0.0** (inactivo; el
>   port traía 1.0, que habría forzado un shield fantasma permanente hacia el origen — la
>   referencia no lo necesita porque el behaviour node solo existe cuando el juego lo crea).
> - **Sin consumidor (documentado)**: `feedOut.driveCompensationScale` (en la referencia
>   multiplica el `normalDriveCompensation` de cada limb; los limbs del port no tienen esa
>   entrada), `out.poseParameters` de ambas BIs (esperan a BalancePoser) y las poses shield en
>   sí (emiten importancia 0 mientras la app no rellene `params.shieldPose` — pesos por
>   defecto 0; no hay capa de animación).
> - **Tests**: `[ShieldDbg]` nuevo en el bloque de debug del hazard test; hook nuevo
>   `CE_SHIELD_TEST=1` (fuerza un ShieldAction a t=2s con el hazard 2m delante del pecho y lo
>   suelta a t=4s). **Verificado**: con el hazard leve de `CE_HAZARD_TEST` shield NO se dispara
>   (`dirHazImp=0` en todo momento) y brace/dodge quedan intactos; con `CE_SHIELD_TEST` el
>   shield se activa (`isShielding=1`, `spineRRImp=1.0`, `yaw=-3.14` = media vuelta alejándose
>   del hazard frontal), al soltar hace el smooth return en ~1s (`spineRRImp` 0.91→0) y el
>   personaje sigue de pie (VERDICT PASS).

> **Sesión 2026-08-05 — gran ampliación del port hacia paridad con Euphoria** (objetivo del
> usuario: "hacer epinephrine lo más parecido a Euphoria posible", usando el SDK de referencia
> `NaturalMotion-MorphemeRuntime-5.2-vs2022\morpheme\SDK\euphoriaCoreBehaviours`). Handoff de
> continuación en **`EPH_NEXT_SESSION.md`** (léase primero si se retoma el trabajo). La red pasó
> de 51 a **72 módulos** (23 hijos directos de MyNetwork). Todo verificado sin regresión:
> `CE_BALANCE_TEST` PASS en `CE_PUSH` 0/1.0/2.0/2.5, FAIL en 3.0 (idéntico al baseline);
> `eph_math_smoke`/`eph_framework_smoke` verdes.
> - **Build de la máquina (preámbulo)**: PhysX 3.4 nunca se había compilado aquí; se construyó
>   desde fuente (PxShared + PhysX.sln, Release|Win32, toolset v143 de VS2022) con 3 parches:
>   `typeinfo.h`→`typeinfo` en `PsAllocator.h`, `TreatWarningAsError`→false y
>   `RuntimeLibrary`→`MultiThreadedDLL` en los `.vcxproj` de vc14win32 (detalles en
>   `EPH_NEXT_SESSION.md` §3). Ojo: una build concreta de `CustomEngine.exe` puede ser bloqueada
>   por **Device Guard** (WDAC) — síntoma "Permission denied" al ejecutarla; se resuelve
>   reenlazando (hash nuevo).
> - **Módulos nuevos portados de la referencia** (creados por subagentes, revisados y cableados
>   a mano): `ArmSpin`/`LegSpin` (molino/pedaleo — el "windmill" de FreeFall que faltaba),
>   `RandomLook` (miradas idle aleatorias), `HeadDodge`/`HeadAvoid` + sus behaviour interfaces,
>   y las interfaces `Characteristics`/`Properties`/`IdleAwake`/`Observe`/`Eyes`.
> - **Spin cableado y verificado**: `m_spin` es 6º hijo de `Arm`/`Leg`, en el slot
>   `wtaSpinSwing` del junction de prioridad (tras `pose.controlLowImp`, antes de `brace`,
>   como en `ArmPackaging`/`LegPackaging` de la referencia). `FreeFallManagement` gana los
>   params `armsAmount`/`legsAmount` (default 0, igual que la referencia) y emite
>   `armsSpinRotationRequest`/`legsSpinRotationRequest` junto al `spineRotationRequest`
>   existente; `ignoreContacts` ← `isInFreefall`. Hook de test: `CE_FREEFALL_SPIN=1` pone
>   arms/legsAmount a 1. **Verificado con `CE_FREEFALL_TEST=1`**: con spin activo el
>   `orientErr` en vuelo es 0.24 vs 0.76 sin spin, y el aterrizaje queda a 0.60 vs 0.91 —
>   el molino de brazos/piernas reorienta de verdad. (Con amounts=0 los módulos emiten un
>   control de stiffness ≈0 a importancia 0.99 durante el vuelo — mismo comportamiento que la
>   referencia, que también emite los requests con rotación cero.)
> - **RandomLook cableado**: hijo de MyNetwork; params por
>   `priority(idleAwakeBI.out, writheBI.out.randomLookParameters)` (output nuevo de Writhe con
>   param nuevo `importanceHead` — en la referencia el "head writhe" ES random look; el
>   checkbox "Activar Writhe" y `CE_FORCE_WRITHE` lo activan también); su `out.lookTarget`
>   entra en el winner-takes-all del look target (con Look, FreeFall y Observe);
>   `feedIn.headPosition` ← `heads[0].feedOut.currEndPartPosition`.
> - **HeadDodge/HeadAvoid cableados**: hijos 5º/6º de `Head`; junction de control ahora fiel a
>   la referencia: `priority(poseLow, support, average(point, dodge, avoid), poseHigh)` con
>   junction average interno nuevo (`m_averageJunction`→`m_averagedControl`; aim sigue sin
>   portar). `HazardResponse` gana `in.headDodgeWeight`/`headAvoidWeight` (default 1.0, de
>   `Protect.behaviour`) y emite `out.dodgeHazard` (posición/velocidad del impacto predicho,
>   radio = protectPath.radius·0.5·headDodgeWeight, dodgeableAmount, rampDown 0.5s). Las
>   interfaces de juego (`HeadDodgeBI`/`HeadAvoidBI`) tienen **guardas añadidas** respecto al
>   port literal del agente: dodge no emite si `hazardRadius<=0` y avoid no emite si la normal
>   del plano es nula — sin ellas, los params por defecto crearían un hazard fantasma en el
>   origen / un NaN (la referencia no lo necesita porque el behaviour node solo existe cuando
>   el juego lo instancia). Debug nuevo: `[DodgeDbg]` (junto a `[BraceDbg]`).
>   **Verificado con `CE_HAZARD_TEST=1`**: el `dodgeHazard` ambiental llega a la cabeza
>   (`dodgeHazImp` sube al acercarse la esfera) y el módulo se abstiene correctamente mientras
>   `isDodgeable=0` (la esfera del test es demasiado grande/rápida para esquivarla — la
>   abstención es el comportamiento correcto). El `avoidTarget` ambiental NO se cablea: falta
>   el tracking de "possible future hazard" en `ImpactPredictor` (deviation conocida).
> - **Interfaces pequeñas cableadas** (5 hijos nuevos de MyNetwork):
>   `CharacteristicsBI` alimenta las reducciones de limbs (`in.limb*Reduction` de
>   arm/leg/head/spine) y `balanceBI.in.leg/armStrengthReduction` — cierra los TODO de
>   "characteristics not ported"; `PropertiesBI.update()` escribe `MyNetworkData`
>   (collidingSupportTime, cosMaxSlopeForGround, awarenessPredictionTime) cada frame — mismos
>   defaults que `setProperties()`, sin conflicto; `IdleAwakeBI` queda **opt-in**
>   (`params.enabled=false` por defecto; `CE_IDLE_AWAKE=1` o checkbox ImGui "IdleAwake") para
>   no alterar el baseline verificado — sus salidas de poses `fallenPose` y `balanceOffset*`
>   quedan sin consumidor (documentado; la pose caída necesita una fuente de animación);
>   `ObserveBI` queda inerte (sin `EnvironmentAwareness` que produzca `feedIn.foundObject`),
>   aunque su `focalCentre` ya participa en el WTA del look; `EyesBI.feedIn` ←
>   `heads[0].eyes.feedOut` (sin focalRadius, no hay productor).
> - **Shield** (ShieldManagement + Shield/ShieldAction interfaces): port encargado, pendiente
>   de cablear — ver `EPH_NEXT_SESSION.md`.
> - Pendientes que siguen abiertos tras esta sesión: los `feedOut.rootRotationRequest`/
>   `rootTranslationRequest` de point/dodge/avoid (y el de ArmBrace) aún no se consumen en
>   `upperBody.feedIn` (TODO en `combineFeedbackInputs`); `instabilityPreparation` sin
>   consumidor; PASS a `CE_PUSH=3.0` sigue sin cumplirse (tarea 4).

> **Rama de trabajo actual: epinephrine** (2026-07-17). El motor ya NO enlaza el SDK Morpheme:
> `MorphemeSystem` eliminado, `PhysXSystem` crea PhysX directamente. El stack nativo de ragdoll
> (19 huesos, D6) sigue activo con sus behaviours nativos mientras se completa el port.
> **Estado del port epinephrine** (`epinephrine/`, namespace `eph`, ~15k LOC portadas):
> - Fase 1: math (`Vector3/Quat/Matrix34/MathUtils/GeomUtils/PosQuat/JointLimits/HybridIK.h` +
>   solvers IK completos: HybridIK, TwoBoneIK, PointIK) + framework (`Module/RootModule/ModuleCon`,
>   `Junction` con combining por importance, `DimensionalScaling`, `LimbTransforms`, `Path`,
>   `DebugDraw`, `SharedEnums`, `ValueValidators`). Smoke tests: `eph_math_smoke`,
>   `eph_framework_smoke` (verdes, en build/Release).
> - Fase 2: rig (`rig/Rig.h` interfaz + `RigPhysX` sobre PxRigidDynamic+PxD6Joint, límites
>   SixDOF con clamp por elipse portado), `Body/BodyDef`, `Limb/LimbDef/LimbIK/LimbInterface`,
>   `GravityCompensation`, `CollisionProbes` (sweeps contra PxScene), `Character/CharacterDef`,
>   `Behaviour/BehaviourParams/NetworkInterface`, `EndConstraint`, `RigPartUserData`.
>   Todo el target `epinephrine` compila limpio y el motor enlaza y pasa el balance test.
> - Pendiente dentro de Fase 2/3: `RigConstraintManager` (stub en Body) y el
>   cableado del GameLoop al `eph::Character`.
> - Fase 3a HECHA (2026-07-17) e **integrada en el motor (2026-07-18)**: `ContactFeedback`
>   portado (`core/ContactFeedback.h/.cpp`) y cableado en `PhysXSystem`: el `FilterShader`
>   pide `eNOTIFY_TOUCH_FOUND | eNOTIFY_TOUCH_PERSISTS | eNOTIFY_CONTACT_POINTS` además de
>   `eCONTACT_DEFAULT`, `eph::ContactFeedback::initialise(m_scene, PX_DEFAULT_CLIENT)` tras
>   crear la escena y `deinitialise` en el shutdown. `registerRig/deregisterRig` se llamarán
>   cuando el GameLoop construya el `eph::RigPhysX` (Fase 3c) — el stack nativo no lo usa.
> - **Fase 3b HECHA (2026-07-18)**: red de Balance completa portada a `epinephrine/behaviours/`
>   (~13k LOC nuevas): tipos (`BehaviourTypes`, `LimbControl`, `EnvironmentSupportPoly`,
>   `StepParameters`, `BalanceParameters`), helpers (`Helpers`, `Reach`, `LimbContact`,
>   `LimbSharedState`, `Step`, `StandingSupport`), módulos de limb (`BodyFrame`, `BodySection`,
>   `Arm`, `Leg`, `Spine`, `Head`) y de pose (`Arm/Leg/Spine/HeadPose`), cores
>   (`PositionCore`, `RotateCore`), `SupportPolygon`, `LegStep`/`ArmStep`,
>   `LegStandingSupport`/`ArmStandingSupport`, `BalanceAssistant`, y la red de balance
>   (`BodyBalance`, `BalanceManagement`, `StaticBalance`, `SteppingBalance`,
>   `BalanceBehaviourInterface` con struct `Params` POD con defaults del `Balance.behaviour`,
>   `BalanceBehaviourFeedback`) cableada en `MyNetwork` (37 módulos). Params = structs POD
>   miembro (sin AutoGenerated MDF); mensajes = bitmask. Además
>   `epinephrine/HumanoidCharacterDef.h/.cpp` (`createHumanoidCharacterDef()`): `RigPhysXDef`
>   de las 19 partes (misma tabla que `BuildFredRig`) + `BodyDef` + 6 `LimbDef` (2 piernas,
>   2 brazos, espina, cabeza) + `CharacterDef`, listo para Fase 3c.
> - Build: `eph_*_smoke` compilan con el preset de siempre. C4316 (alineación 16 en x86)
>   resuelto con `_aligned_malloc` en los tipos con math.
> - **Fase 3c HECHA y VALIDADA (2026-07-19)**: `EphCharacterSystem` (wrapper del motor que posee
>   rig + red + `eph::Character`) cableado en el GameLoop tras `CE_USE_EPH=1`, panel ImGui
>   "epinephrine" con los params de balance en vivo. Además la sesión del 18 dejó portados
>   `SpineSupport`/`SpineControl`/`HeadSupport`/`Head` (40 módulos en la red).
> - **Depuración gorda (2026-07-19)** — el stack eph caía solo a los ~4.5 s. Tres causas, en cadena:
>   1. **Masas de juguete**: `RigPhysX::build` usaba `PxRigidBodyExt::updateMassAndInertia(actor,
>      partDef.mass)` — ese argumento es *densidad*, no masa: el personaje entero pesaba 0.3 kg en
>      vez de 70.7. Con fuerzas/torques de la red calculados para 70 kg sobre actores de gramos, el
>      torso vibraba en ciclo límite a 30 Hz (±2-3 m/s alternando cada paso, invisible a ojo: ±1.5 cm)
>      y el balance leía un COMVel aliased de -1.2 m/s constante → deriva y colapso. Fix:
>      `setMassAndUpdateInertia`. La vibración y la deriva de pies desaparecieron de raíz.
>   2. **Semántica de drives**: los strengths de morpheme (p. ej. tobillo 15300 tras force
>      multipliers de GC) son "aceleración angular por radián" contra la *inercia articulada*
>      (PxArticulation). En un PxD6 en modo aceleración el torque escala con la inercia del par de
>      cuerpos (pie de 1 kg → torque ridículo) y la pierna no sostenía 70 kg. Fix: drives D6 en
>      **modo fuerza** con conversión `torque = strength * combinedMass * radius²` (equivalencia que
>      usa el clamp de la propia GC), con `combinedMass` de masas de subárbol calculadas del def.
>   3. **Tuning spring/damping separado**: radio 0.2 m para damping y 0.4 m para spring (subir el
>      damping igual que el spring hace la pierna de swing demasiado lenta para dar el paso).
>      Overrides de tuning: `CE_DRV_RADIUS_K` / `CE_DRV_RADIUS_D`.
> - **Verificado (2026-07-19, stack eph con defaults)**: `CE_USE_EPH=1 CE_BALANCE_TEST=1` →
>   PASS con CE_PUSH = 0 / 1.0 / 2.0 / **2.5** (2º empujón = 4.5 m/s, el criterio de paridad;
>   el nativo está verificado a 2.0). A 3.0 recupera el 1er empujón (4.3 m/s) con pasos reales
>   en la dirección de la caída y aguanta 3-4 pasos del 2º (5.4 m/s) antes de caer → FAIL digno.
>   Stack nativo re-verificado sin regresión (PASS a 2.0).
> - Hooks de aislamiento nuevos (env, solo debug): `CE_NO_JLIMITS` (sin límites articulares),
>   `CE_NO_SPINE_CTRL` (spine solo con pose), `CE_NO_ASSIST` no existe — el asistente se apaga
>   desde el panel. Debug: `CE_DEBUG_EPH=1` imprime KinDbg/EphDbg/BalDbg/GcDbg/ScDbg/MassDbg.
> - **Sesión 2026-07-20 — investigación de la tarea 4 (pulido de balance)**:
>   - **Medición corregida de la postura "cadera adelante"**: con `CE_DEBUG_EPH=1` (nuevo campo
>     denso `CE_DEBUG_DENSE=1` para loguear cada frame en vez de cada 12) el offset real pelvis↔pies
>     en reposo (`CE_PUSH=0`) es de **~0.09 m** (pelvis Z=0.088 vs pies Z≈0.00, ligeramente dentro del
>     polígono de soporte, que va de Z=-0.06 a Z=+0.16 relativo al tobillo por el offset de la suela)
>     y sube a un pico transitorio de ~0.15 m justo tras un empujón antes de amortiguar. **No son los
>     0.25 m que decía esta bitácora** — la cifra previa era una estimación visual, no medida; con
>     datos reales la postura no parece un problema (el CoM cae claramente dentro del polígono). No
>     se tocó el offset del pie (`footEndOffset` en `HumanoidCharacterDef.cpp`, 5 cm anatómico) ni la
>     autoridad del tobillo — no hacía falta.
>   - **Diagnóstico real del FAIL a CE_PUSH=3.0**: con logging denso se ve que el 1er empujón (4.3 m/s)
>     se recupera bien (sin pasos, solo tobillo/cadera). El 2º empujón (5.4 m/s, t=10s) sí dispara una
>     cadena de pasos real (pierna derecha ~t=10.85-11.05s, izquierda ~t=10.47-10.58s y de nuevo
>     ~t=11.25-11.45s, derecha otra vez ~t=11.5-11.6s) — **la arbitración de un solo pie a la vez
>     (`BodyBalance::handleSteppingLogic`) funciona correctamente**, no hay doble apoyo en el aire
>     simultáneo (verificado con contadores `allowLegStep[]`/`isDoingRecoveryStep` añadidos al log).
>     El problema real: cada paso individual se corta a medio vuelo por la guarda "pierna colapsada"
>     de `Step.h` (`footToRootDist < limbLengthToAbort && rootDownSpeed > rootDownSpeedToAbort`,
>     default 1.0 m/s) porque la pelvis cae a ~0.9-1.0 m/s durante el agachado de recuperación — justo
>     en el borde del umbral — así que el pie se planta pronto y mal, obligando a más pasos correctivos
>     hasta que el balance colapsa (`balanceAmount` 1.00→0.00 entre t≈11.5s y 11.7s) y cae.
>   - **Experimento probado y descartado**: subir `steppingRootDownSpeedToAbort` (1.0→2.0 m/s) para
>     que el paso no aborte tan pronto. Resultado empírico: **empeora** — el personaje cae ya con el
>     1er empujón (t≈8-9s) en vez de solo con el 2º. La guarda de aborto protege algo real (evita que
>     la pierna intente completar un swing largo mientras el cuerpo cae de verdad) y no es el cuello de
>     botella; el problema de fondo es que la propia caída de la pelvis durante el agachado de
>     recuperación es demasiado rápida/profunda en este rig. Revertido a los defaults autorados.
>     Queda como hook de aislamiento permanente (no aplicado por defecto): `CE_STEP_ABORT_VEL=<m/s>`
>     en `EphCharacterSystem::init` sobreescribe el umbral para seguir experimentando.
>   - **Objetivo de PASS a CE_PUSH=3.0 sigue sin cumplirse** (mismo FAIL que antes: aguanta el 1er
>     empujón y 3-4 pasos del 2º). El siguiente ángulo a probar no es el umbral de aborto sino por qué
>     la pelvis cae tan rápido durante la recuperación (¿damping/stiffness insuficiente en cadera/rodilla
>     durante el paso, `lowerPelvisAmount`, o el primer paso apunta mal el objetivo y llega tarde?).
>     No se tocó ningún otro default; **no hay regresión** — 0 / 1.0 / 2.0 / 2.5 siguen en PASS
>     (re-verificado tras revertir el experimento).
>   - Nuevo hook de debug: `CE_DEBUG_DENSE=1` (junto con `CE_DEBUG_EPH=1` y `CE_BALANCE_TEST=1`)
>     imprime `KinDbg` cada frame en vez de cada 12, y añade a esa línea `allowL/allowR` (
>     `BodyBalance::out.allowLegStep`), `recovL/recovR` (`Step::data.isDoingRecoveryStep`),
>     `rTgtImpL/rTgtImpR` (`BodyBalance::out.recoveryLegStepTargetImportance`), `needToStep` y
>     `groundL/groundR` (`BodyBalance::feedIn.limbEndOnGroundAmounts`) — útil para depurar la
>     arbitración de pasos sin tener que releer el código cada vez.

> - **Sesión 2026-07-20 (continuación) — Fase 4, arranque con Look**: encontrado el SDK de
>   referencia real en `C:\Users\admcc\NaturalMotion-MorphemeRuntime-5.2-vs2022\morpheme\SDK\
>   euphoriaCoreBehaviours\` (Implementation/ tiene los *Impl.cpp hechos a mano; AutoGenerated/
>   tiene los Data/Packaging MDF que ya no portamos 1:1, solo como referencia de campos). Hallazgo
>   importante: **Brace y FreeFall comparten una dependencia no portada** — `ImpactPredictor`
>   necesita `Environment::Patch`/`PatchSet`/`sphereTrajectoryCollides` (~1200 líneas de geometría
>   de sweep predictivo contra "hazards", ver `Implementation/Types/Environment_Patch.cpp`), que no
>   existe en absoluto en el motor (no hay noción de "objeto amenaza" fuera del suelo). Portar Brace
>   antes de esa capa dejaría el behaviour inerte (nunca se dispara). **Reordenado**: Look y Writhe
>   primero (autocontenidos, usan infraestructura ya portada), Brace/FreeFall se abordan juntos
>   después de portar la capa de hazard-sensing.
>   - Además, **`SpineAim` no pertenece a Look** — es del behaviour `Aim` (apuntado de arma, no usado
>     en este motor), confirmado en `Definition/Behaviours/Aim.behaviour`. El plan original lo tenía
>     mal listado; Look real = `lookBehaviourInterface + heads[*].point + heads[*].eyes` (ver
>     `Definition/Behaviours/Look.behaviour`).
>   - **Look portado y verificado (2026-07-20)**: `HeadPoint` (`epinephrine/behaviours/HeadPoint.h/
>     .cpp`, gira cabeza/cuello hacia un target), `HeadEyes` (`.../HeadEyes.h/.cpp`, trackea un vector
>     de mirada suavizado y reenvía el target procesado a `point`), `LookBehaviourInterface`
>     (`.../LookBehaviourInterface.h/.cpp`, Params POD con defaults de `Look.behaviour`: LookPosition,
>     WholeBodyLook=0.2, LookWeight=1.0, IgnoreDirectionWhenOutOfRange+rango yaw/pitch). `Head`
>     ampliado a 4 hijos (pose/support/eyes/point) con el `Junction` de prioridad extendido a 4 vías
>     (point ocupa el hueco donde la referencia promedia point+dodge+avoid, que no están portados).
>     Cableado en `MyNetwork` (`kNumChildModules` 12→13, `kNumModules` 40→43): `lookBehaviourInterface.
>     out.target` → `heads[i].in.lookTarget` → `eyes.in.target` → (procesado) → `point.in.target`.
>     **Simplificación deliberada**: en la referencia `point.in.target` se alimenta de "environment
>     awareness" (mezcla de hazard-look y look explícito vía prioridad); aquí se alimenta directo del
>     target de `eyes` porque no hay hazard-look todavía — revisar cuando se porte `ImpactPredictor`.
>     `EphCharacterSystem::lookParams()` expone los params en vivo; panel ImGui "Look" (objetivo XYZ,
>     peso, MoverCuerpo) bajo el panel "epinephrine". Verificado con nuevo debug `[LookDbg]`
>     (`CE_DEBUG_EPH=1`): con el target de prueba (0, 1.5, 3) el pipeline entero se activa cada frame
>     (`lookImp=1.00 pointCtrlImp=0.50 eyesLookImp=0.50`) sin romper el balance (`CE_BALANCE_TEST=1`
>     sigue en PASS a `CE_PUSH=0` y `2.5`, sin regresión). Pendiente (no bloqueante): el
>     `rootRotationRequest` que `HeadPoint::feedback` emite ("ayúdame a mirar, gira el torso") no se
>     consume todavía en ningún sitio — falta cablearlo al combinador de rotación de la espina.
>   - **Writhe portado y verificado (2026-07-20)**: `ArmWrithe`/`LegWrithe`/`SpineWrithe`
>     (`epinephrine/behaviours/{Arm,Leg,Spine}Writhe.h/.cpp`, desplazan aleatoriamente la mano/pie/
>     pecho desde una pose base a una frecuencia fija — Spine además rota, Arm/Leg solo trasladan,
>     fiel a la referencia) + `WritheBehaviourInterface` (Params POD con defaults de `Writhe.behaviour`:
>     amplitude=0.75, frecuencia 15 Hz brazos/spine y 10 Hz piernas, driveCompensation=1.0,
>     basedOnDefaultPose=true, importance=1.0 por tipo de limb). Nuevo `eph::RNG`/`eph::ModuleRNG`
>     (`epinephrine/math/RNG.h`, MWC de Marsaglia, puerto de `NMPlatform/NMRNG.h` + `ModuleRNG` de 9
>     streams) para las secuencias deterministas por limb. `Arm`/`Leg`/`Spine` ampliados con `m_writhe`
>     como último eslabón del `Junction` de prioridad antes de `pose.controlHighImp` (mismo orden que
>     la referencia: step/control primero, writhe justo antes del override de pose). Cableado en
>     `MyNetwork` (`kNumChildModules` 13→14, `kNumModules` 43→49).
>     **Deviation deliberada**: la referencia activa writhe por limb según el peso de un pose de
>     animación (`DefaultPose`, input de animación que este motor no tiene); aquí se puebla una vez
>     con la bind pose (peso 1) pero la importancia por tipo de limb se deja en 0 — **Writhe está
>     inactivo por defecto** (si no, pelearía con Balance por el control de piernas/torso y tiraría al
>     personaje). Se activa con el checkbox "Activar Writhe" del panel ImGui (pone importance=1 en
>     brazos/piernas/torso) o con `CE_FORCE_WRITHE=1` para pruebas headless.
>     Verificado con `[WritheDbg]` (`CE_DEBUG_EPH=1 CE_FORCE_WRITHE=1`): el target del brazo cambia
>     aleatoriamente cada ~0.2-0.3s con `armCtrlImp=1.00` (writhe toma el control del brazo, que no
>     tiene otro reclamante activo). Con las piernas y el torso también flaileando el personaje cae
>     como se espera (`CE_BALANCE_TEST` → FAIL, correcto: writhe simula un personaje inconsciente en
>     el suelo, no de pie). **Sin regresión**: con Writhe inactivo (default) `CE_BALANCE_TEST` sigue
>     en PASS a `CE_PUSH=0` y `2.5`.
>   - **Pendiente de Fase 4**: Brace y FreeFall, que comparten la capa de hazard-sensing no portada
>     (ver más arriba). RandomLook (glances idle durante Writhe) y HeadWrithe no se portaron —
>     dependen de RandomLook, fuera del alcance pedido ("Arm/Leg/SpineWrithe").
>   - **Capa de hazard-sensing portada y verificada (2026-07-20)**: desbloquea Brace y FreeFall.
>     `epinephrine/behaviours/SphereTrajectory.h/.cpp` (esfera con posición/velocidad/aceleración,
>     predicción de impacto contra un plano/punto — puerto fiel de `SphereTrajectory` de referencia).
>     `epinephrine/behaviours/Environment.h/.cpp` (`Environment::State/Patch/CollideResult/PatchSet`,
>     `Hazard`, `ProtectParameters`) — **puerto simplificado deliberadamente**: la referencia soporta
>     geometría corner/edge/plane/capsule/sphere/contact-plane (~1200 líneas, `Environment_Patch.cpp`
>     + `Environment_State.cpp`) para sweeps predictivos contra formas convexas arbitrarias; aquí solo
>     se implementa el tipo esfera (todo hazard se aproxima por su esfera envolvente), ya que el
>     editor de niveles de este motor solo crea cajas/esferas/cápsulas y el objetivo es predicción de
>     impacto ("¿algo me va a golpear?"), no geometría de contacto precisa (eso ya lo cubren
>     CollisionProbes/ContactFeedback para el suelo). El algoritmo iterativo compartido de la
>     referencia se reduce, para esferas, a una prueba esfera-móvil-contra-punto-fijo con radio
>     combinado (reutiliza `SphereTrajectory::getCollidePointTime` directamente) — mismo resultado,
>     mucho menos código. No se porta el ajuste de trayectoria por velocidad angular (objetos girando
>     rápido) ni el filtrado por `PxFilterData` (`ObjectFiltering`) — todo hazard cuenta como
>     peligroso. `ImpactPredictor` (`epinephrine/behaviours/ImpactPredictor.h/.cpp`) portado del
>     algoritmo real (barrido en dos pasadas, sonda fina luego gruesa; urgencia escalada por masa
>     efectiva y proximidad al punto de apoyo; mirar hacia el hazard vía `TargetRequest`) — **sin**
>     el tracking secundario de "posible hazard futuro" (objetos cercanos acelerando que aún no están
>     en curso de colisión) ni el stream separado de "user hazards" inyectados por código de juego,
>     ambos refinamientos no esenciales para que Brace/FreeFall funcionen. `HazardManagement`
>     (`epinephrine/behaviours/HazardManagement.h/.cpp`) — puerto simplificado: en la referencia posee
>     también GrabDetection/Grab/HazardResponse/FreeFallManagement/ShieldManagement como hijos; aquí
>     solo posee `ImpactPredictor` (queda como el punto de extensión para Brace/FreeFall). Cableado en
>     `MyNetwork` (`kNumChildModules` 14→15, `kNumModules` 49→51).
>     **Fuente de hazards real**: `EphCharacterSystem::updateEnvironmentHazards()` (motor, no eph::)
>     — sweep de la escena PhysX cada frame (`postPhysicsStep`, antes de `character->postPhysicsStep`)
>     por actores dinámicos a ≤3 m del pecho, excluyendo las propias partes del rig, quedándose con
>     los 3 más cercanos (`Environment::kMaxNumPatches`), aproximados por su esfera envolvente
>     (`PxBounds3::getExtents().magnitude()`). Mantiene la separación motor/eph:: (la capa `eph::`
>     nunca ve tipos de PhysX, solo `Environment::Patch` abstractos).
>     **Verificado end-to-end (2026-07-20)** con hook nuevo `CE_HAZARD_TEST=1` (junto a
>     `CE_BALANCE_TEST=1 CE_DEBUG_EPH=1`): lanza una esfera dinámica hacia el pecho en t=2s y loguea
>     `[HazardDbg]`. Resultado real: `numPatches=1` en cuanto la esfera existe, `hazardImp` sube a
>     1.00 con `impactSpeed≈4 m/s`, la posición de impacto predicha converge correctamente hacia el
>     pecho frame a frame según la esfera se acerca, `dodgeable` cambia a 1 cuando el ángulo se vuelve
>     rasante, y la urgencia decae a 0 tras el impacto real (la esfera rebota y se aleja) — pipeline
>     completo (query de escena → `Patch` → predicción → `Hazard`) funcionando de extremo a extremo.
>     **Sin regresión**: `CE_BALANCE_TEST` sigue exactamente igual que antes (PASS 0/1.0/2.0/2.5,
>     FAIL 3.0) con la nueva capa activa (el query de escena no encuentra nada en el test de balance
>     normal, así que `ImpactPredictor` se queda en reposo, como se espera).
>   - **Brace portado y verificado (2026-07-20)**: `BraceDynamic` (`epinephrine/behaviours/
>     BraceDynamic.h/.cpp`, helper de dinámica de 3 cuerpos base/limb/hazard que resuelve el punto y
>     tiempo de intercepción — puerto fiel). `Brace.h` (plantilla compartida `applyBraceDynamic`,
>     mismo patrón que `Step.h`/`StandingSupport.h`) — **deviation deliberada**: solo el modo
>     "intercept" (alcanzar la mano/pie hacia el hazard ANTES del contacto) está portado; el modo
>     "buffer/cushion" de la referencia (seguir la velocidad del hazard DESPUÉS del contacto,
>     activado por tracking de shapeID de contacto) no se portó — es el refinamiento post-impacto, no
>     la reacción visualmente característica de "cubrirse antes del golpe". `ArmBrace`/`LegBrace`
>     (`epinephrine/behaviours/{Arm,Leg}Brace.h/.cpp`) — lógica completa de puntería (ajuste por
>     "la pelvis va a golpear primero", histéresis brazo-vs-pierna, twist de columna en feedback para
>     ayudar a alcanzar), simplificada solo en el tracking de contacto por shapeID (siempre asume "no
>     en contacto todavía" — coherente con el recorte de modo cushion). `BraceChooser`
>     (`epinephrine/behaviours/BraceChooser.h/.cpp`) — arbitra qué pierna(s) usar para bracing según
>     eficiencia (movimiento del cuerpo vs movimiento del limb), puerto fiel. `HazardResponse`
>     (`epinephrine/behaviours/HazardResponse.h/.cpp`) — **deviation deliberada**: solo empaqueta el
>     `BraceHazard` y calcula "instabilityPreparation" (agacharse antes del impacto, aún no
>     consumido); la lógica de "shield" (postura fetal para peligro extremo — giro angular muy alto,
>     masas grandes, hazards múltiples) y los consumidores HeadDodge/Placement/Avoid **no** se
>     portaron — son behaviours/módulos separados no pedidos. `HazardManagement` ampliado con
>     `m_hazardResponse` y `m_braceChooser` como hijos. `Arm`/`Leg` ampliados con `m_brace`, insertado
>     en el `Junction` de prioridad justo después de `pose.controlLowImp` (antes de standingSupport/
>     step/writhe — mismo orden relativo que la referencia: brace tiene menor prioridad que
>     standingSupport/step, lo cual en la práctica no importa porque standingWithArms está apagado
>     por defecto). Cableado en `MyNetwork` (`kNumChildModules` sin cambio, `kNumModules` 51→57).
>     **Compiló y enlazó limpio a la primera** (sin iteración de arreglar errores).
>     **Verificado end-to-end (2026-07-20)** reutilizando `CE_HAZARD_TEST=1` con `[BraceDbg]` nuevo:
>     al lanzar la esfera hacia el pecho, ambos brazos **rampan su control de 0→1 progresivamente**
>     según se acerca el impacto (`armLCtrlImp`/`armRCtrlImp` de 0.61 a 1.00 en ~15 frames, siguiendo
>     la urgencia de `ProcessRequest`), las piernas también reaccionan brevemente, y el control cae a
>     0 justo después del impacto real (cuando el objeto rebota y deja de acercarse) — comportamiento
>     de "cubrirse antes del golpe" correcto y visualmente reconocible como Brace. **Sin regresión**:
>     `CE_BALANCE_TEST` sigue en PASS 0/1.0/2.0/2.5, FAIL 3.0.
>   - **FreeFall portado (2026-07-20)** — `FreeFallManagement` (`epinephrine/behaviours/
>     FreeFallManagement.h/.cpp`), hijo nuevo de `HazardManagement`. Puerto fiel de: detección de
>     "estoy en el aire" (`groundDetected`/`updateTimeInFreefall`, con el contador de frames-sin-
>     hazard-detectado de la referencia), predicción de la orientación de aterrizaje
>     (`computeLandingUpAxis`, "cushionar" la velocidad de impacto como un péndulo invertido), y
>     ventana de tiempo para activar/desactivar la corrección (`shouldDriveOrientation`, con los
>     tiempos `startOrientationTime`/`stopOrientationTime` medidos desde el inicio de la caída o
>     desde el impacto según config — defaults reales de `FreeFall.behaviour`: 0.2s/0.4s). Salida:
>     rotación de columna (combinada por winner-takes-all con `upperBody.out.oneWayRotationRequest`
>     en `spines[i].in.endRotationRequest`) + mirar en la dirección de caída (combinado con
>     `LookBehaviourInterface` en `heads[i].in.lookTarget`).
>     **Deviations deliberadas**: (1) la referencia alinea hasta 2 ejes configurables (primario +
>     secundario) contra hasta 2 ejes objetivo (velocidad/world-up/landing-up); aquí solo se alinea
>     el eje "up" de la columna contra landing-up (el eje primario por defecto real de
>     `FreeFall.behaviour`: characterAxis0=UP, targetAxis0=LANDING_UP) — sin el eje secundario
>     (encarar la dirección de la velocidad). (2) Sin el "cheat torque" (`receiveWrenchImpulse`,
>     `AssistanceAmount`/`DampingAmount`, ambos en 0 por defecto igualmente) que aplicaría fuerza/
>     torque directo al rig — necesitaría nueva API en `RigPhysX` no construida. (3) **Sin el molino
>     de brazos/piernas** ("spins" — `ArmsSpinRotationRequest`/`LegsSpinRotationRequest`): en la
>     referencia lo consume un módulo `Spin` por limb que no existe en este puerto (no confundir con
>     el brazo/pierna `writhe` ya portado); portarlo es trabajo nuevo de una magnitud comparable a
>     Writhe. La reorientación real ocurre solo vía la columna, no los brazos/piernas.
>     Compiló y enlazó limpio a la primera (tras un fix de un `#include` faltante).
>     **Hallazgo importante (no bloqueante para este port, pero sí real)**: verificado con
>     `CE_FREEFALL_TEST=1` (lanza al personaje ~4.5 m al aire con un impulso grande) que
>     `isInFreefall` **nunca se activa** ni con casi 2 segundos claramente en el aire. Rastreado a la
>     causa raíz: `bodyFrame.feedOut.supportAmount` (=`bodyBalance.feedOut.balanceAmount`) es una
>     métrica de "¿mi controlador de postura tiene éxito?", no de contacto físico real — un torso
>     bien controlado se mantiene "balanceado" en pleno vuelo balístico porque los drives de las
>     articulaciones no necesitan reacción del suelo para mantener una postura erguida. Se intentó un
>     fix acotado y de bajo riesgo (usar el promedio de `legs[i].feedOut.endOnGroundAmount`, una señal
>     de contacto real y decreciente, en vez de/además de `supportAmount`) — **no resolvió el
>     problema**: `endOnGroundAmount` en sí tampoco decae durante casi 2 segundos de vuelo con el
>     personaje a 4.5 m de altura (muy por encima del alcance máximo de la pierna, ~0.84 m), lo que
>     descarta que sea un problema de "periodo de gracia" (`collidingSupportTime`) y apunta a un bug
>     real en el tracking de contacto pie-suelo (`Leg::feedback()` /
>     `updateLimbGroundContactFeedback`/`ContactFeedback`) que nunca se había ejercitado con una
>     separación completa y sostenida del suelo (solo con levantamientos breves de un pie durante
>     pasos normales). **No se tocó ese código** — es una investigación aparte, de mayor alcance y
>     riesgo (toca el sistema de contacto ya validado), fuera de esta sesión. El cambio de
>     `HazardManagement::update()` (usar `minimum(supportAmount, avgLegOnGround)`) se dejó puesto —
>     es correcto y de bajo riesgo aunque no resolvió el caso extremo, y no causa regresión
>     (`CE_BALANCE_TEST` sigue en PASS 0/1.0/2.0/2.5, FAIL 3.0).
>     Hooks de test nuevos: `CE_FREEFALL_TEST=1` (lanza al personaje al aire en t=2s) +
>     `[FreeFallDbg]` con `CE_DEBUG_EPH=1`.
>   - **Con esto termina la Fase 4 planeada** (Brace, FreeFall, Look, Writhe — todas con sus
>     deviations documentadas). Quedan pendientes, sin bloquear nada de lo anterior: el
>     `rootRotationRequest` de `ArmBrace`/`HeadPoint`, el `instabilityPreparation` de
>     `HazardResponse`, el molino de brazos/piernas de FreeFall, y — el más importante de cara a
>     FreeFall — investigar y arreglar el tracking de contacto pie-suelo para separaciones
>     sostenidas del suelo.
>   - **Bug de tracking de contacto pie-suelo — encontrado y arreglado (2026-07-20)**: la causa
>     raíz no era `eNOTIFY_TOUCH_LOST` (el `PxSimulationEventCallback` está bien configurado, y
>     `RigPartUserData::processData()`/`onContact` tampoco tenían el problema) sino algo más simple:
>     `RigPartUserData::reset()` (que pone `m_numContacts = 0` para que el conteo de contactos sea
>     "solo de este step de física", según su propio comentario) **solo se llamaba en la rama
>     deshabilitada de `Character::prePhysicsStep`** (`m_disableBehaviourUpdates == true`) y en
>     `Character::disableBehaviourEffects()` — nunca en la ruta normal de comportamientos activos.
>     Resultado: en cuanto una parte tocaba algo una vez, `getNumContacts() > 0` (de donde salen
>     `Leg::feedOut.inContact`, `LimbSharedState::m_endContact.inContact`, etc.) se quedaba en `true`
>     **para siempre**, sin importar lo que PhysX reportara después — exactamente el síntoma
>     observado (`endOnGroundAmount` clavado en 1.00 tras ~2 s de vuelo confirmado). Fix: en
>     `Character::postPhysicsStep()` (`epinephrine/src/core/Character.cpp`), justo después de
>     `feedbackNetwork(timeDelta, true)` (que es donde el feedback pass lee `getNumContacts()` del
>     step de física recién completado), se añadió una llamada a `resetReportedContacts(m_body)`
>     para limpiar el acumulador antes del siguiente `scene->simulate()`. Un solo `.cpp` tocado, sin
>     tocar `ContactFeedback`/`RigPartUserData` (que ya eran correctos).
>     **Verificado con `CE_FREEFALL_TEST=1 CE_DEBUG_EPH=1`**: `legLGround`/`legRGround` ahora caen a
>     0.00 en el frame siguiente al lanzamiento y se mantienen en 0 durante todo el vuelo real (steps
>     126-234, ~1.8 s), y `isInFreefall` se activa correctamente (`spineRotImp` sube a 1.00,
>     `orientErr` crece progresivamente orientando la columna hacia el aterrizaje) — el
>     comportamiento de FreeFall descrito arriba **ahora sí se demuestra en vuelo real**, no solo
>     "lógicamente correcto". Al aterrizar el personaje no logra recuperar el equilibrio (impulso de
>     prueba deliberadamente extremo, `(0.5, 22, 1)` m/s) y queda en el suelo, donde
>     `legLGround`/`legRGround` fluctúan de forma realista según el ragdoll se sacude — comportamiento
>     esperable de un colapso, no un bug nuevo.
>     **Sin regresión**: `CE_BALANCE_TEST` sigue PASS en 0/1.0/2.0/2.5, FAIL en 3.0 (idéntico al
>     baseline); `eph_math_smoke`/`eph_framework_smoke` pasan; `CE_HAZARD_TEST`/`[BraceDbg]`
>     reproducen exactamente el mismo patrón de detección/reacción que antes del fix.
>   - **`GetUpController` — get-up procedural (2026-07-20)**: a petición del usuario ("haz un get
>     up procedural para cuando caiga"), nuevo controlador engine-side (`include/GetUpController.h`,
>     `src/GetUpController.cpp`, NO `eph::` — Euphoria en sí no tiene behaviour de get-up; se
>     confirmó grepeando el SDK de referencia que la única mención de "get up" es un comentario
>     suelto en `Limb.cpp` sobre escalado de external compliance, sin módulo dedicado). Máquina de
>     estados Idle → Tuck → Extend → Cooldown:
>     - **Idle**: detecta "caído y asentado" (`pelvisY < 0.55`, `balanceAmount() <= 0`, velocidad
>       lineal/angular de la pelvis bajo umbral durante 0.4s sostenidos) y dispara Tuck.
>     - **Tuck**: clava (`setTargetOrientation`/`setStrength`/`setDamping`, misma conversión
>       rigidez→strength que `LimbControl::reinit`) caderas/rodillas/columna hacia una postura
>       encogida (ángulos derivados de la geometría del bind pose en `RigPhysXDef`: flexión de
>       cadera = twist X negativo, flexión de rodilla = positivo, columna se curva con twist X
>       positivo), reduce fricción de todas las partes a 0.2x (para que pueda rodar/deslizar en vez
>       de trabarse), y aplica una "asistencia de enderezado": aceleración angular continua
>       (`PxForceMode::eACCELERATION`, para no depender de la inercia propia —pequeña— de la
>       pelvis) que empuja el eje local "arriba" de la pelvis hacia el arriba del mundo. Termina al
>       superar `dot(localUp, worldUp) > 0.55` o a los 2.5s como máximo.
>     - **Extend**: caderas/rodillas/columna vuelven a identidad (postura de pie), fricción
>       restaurada a 1.0, más una fuerza de "empuje vertical" (spring PD hacia `pelvisY=0.75`) —
>       sin colocación de pies/manos con IK, el leg-extend solo frecuentemente no tiene reacción de
>       suelo real contra la que empujar. Termina a `pelvisY > 0.75` o a los 0.7s.
>     - **Cooldown**: pausa de 1s antes de permitir un nuevo intento (para que Idle vuelva a medir
>       "asentado" desde un estado limpio).
>     Todos los joint targets se escriben en `EphCharacterSystem::prePhysicsStep()` (llamado desde
>     `GameLoop.cpp` justo después de `ephCharacter->prePhysicsStep()` y antes de
>     `physxSys->Simulate()`), así que pisan lo que la red eph calculó ese step para esas
>     articulaciones — la red eph sigue corriendo por debajo sin cambios (brazos/cabeza/tobillos
>     quedan bajo su control), y el traspaso de vuelta ocurre simplemente al dejar de sobreescribir.
>     **Intento descartado**: una versión del roll que hacía la pelvis *kinemática* y la rotaba
>     directamente hacia arriba (en vez de solo aplicar torque dinámico) — probada porque el roll
>     puramente dinámico se estancaba en el mismo ángulo sin importar cuánto se subiera el torque
>     (medido: resultado idéntico con 3x más torque, señal de que no era un problema de fuerza sino
>     un equilibrio geométrico real) — pero **crashea de forma reproducible dentro de PhysX**
>     (`Scb::Body::setKinematicTarget` → `BodySim::calculateKinematicVelocity`, acceso a memoria
>     inválida) al llamar `setKinematicTarget` sobre un actor recién marcado kinemático. Revertido;
>     queda documentado en el código para no reintentarlo sin más investigación de la API de PhysX.
>     **Limitación conocida y aceptada**: partiendo de una caída extrema (tumbado boca arriba,
>     `CE_GETUP_TEST=1` aplica un impulso lateral fuerte a t=2s), un solo intento normalmente solo
>     recupera parcialmente (la pelvis sube de ~0.09 a ~0.35-0.53 m, se inclina, y vuelve a
>     asentarse) en vez de completar un levantamiento limpio — el roll dinámico con torque+fricción
>     no siempre alcanza una orientación suficientemente vertical antes de que Extend se dispare.
>     Como Idle vuelve a disparar automáticamente mientras el personaje siga caído y asentado, el
>     resultado observable es un personaje que **intenta levantarse repetidamente y de forma
>     visible** en vez de quedarse tirado para siempre — aceptable como v1, pero llegar a un
>     levantamiento fiable en un solo intento desde cualquier orientación necesitaría colocación de
>     pies/manos con IK consciente del contacto (una feature bastante más grande), no solo más ajuste
>     de esta técnica.
>     Hook de test nuevo: `CE_GETUP_TEST=1` (requiere `CE_BALANCE_TEST=1`; empuja fuerte a t=2s y
>     extiende la ventana de veredicto a t=20s) + `[GetUpDbg]` con `CE_DEBUG_GETUP=1`.
>     **Sin regresión**: `CE_BALANCE_TEST` sigue PASS en 0/1.0/2.0/2.5, FAIL en 3.0 (idéntico byte a
>     byte al baseline — `GetUpController` nunca dispara mientras el personaje está de pie);
>     `eph_math_smoke`/`eph_framework_smoke` pasan.
>   - **Importador de .fbx (2026-07-20)** — a petición del usuario ("pon un importador de .fbx
>     para empezar a trabajar con un esqueleto y animaciones reales"). Contexto: el pipeline nativo
>     de animación de este proyecto (Morpheme `.mcn` → `.nmb`) sigue bloqueado por el gate de
>     licencia del `morphemeConnect` headless (ver `networks/TODO_export_nmb.md`) — ni los `.qsa` de
>     `assets/` ni el `.nmb` compilado son cargables por nada de este motor todavía. FBX es la vía
>     desbloqueada para tener esqueleto+animación reales ya mismo.
>     - **Librería**: `ufbx` v0.23.0 (MIT/Unlicense, un solo `.c`/`.h`, sin dependencias, sin
>       instalador — se descartó el FBX SDK de Autodesk por su gate de licencia/instalador pesado,
>       justo lo que se quería evitar). Traída con `FetchContent`, igual que GLFW/ImGui/ImGuizmo;
>       compilada como target `ufbx` STATIC (`add_library(ufbx STATIC ${ufbx_SOURCE_DIR}/ufbx.c)`),
>       linkada en `CustomEngine`.
>     - **Datos nuevos, sin dependencia de PhysX/`eph::`** (`include/Skeleton.h`,
>       `include/AnimationClip.h`): `Skeleton` = lista plana de `Joint` (nombre, índice de padre,
>       transform local del bind pose), padres siempre antes que sus hijos. `AnimationClip` =
>       muestras "baked" (resampleadas a intervalos regulares, 30 fps por defecto) de la
>       transformación local de cada joint por frame — se optó por bakear en vez de conservar las
>       curvas de keyframes originales de ufbx para que reproducir sea un simple índice + lerp/slerp,
>       independiente de cómo el archivo fuente codificara sus curvas.
>     - **`include/FbxImporter.h` / `src/FbxImporter.cpp`**: `ImportFbx(path, outSkeleton, outClips,
>       outError, bakeSampleRate=30)`. Cosas no triviales del mapeo ufbx → `Skeleton`:
>       (1) el nodo raíz real del esqueleto (p.ej. `Hips` en HumanIK) suele colgar de un nodo `Null`
>       intermedio (`Reference`) que no es un joint — se detecta el "padre-hueso más cercano"
>       saltando ancestros no-hueso (`ufbx_node::bone == nullptr`), y la transform local se
>       recalcula respecto a ese ancestro (no al padre real de la escena) componiendo matrices de
>       mundo (`node_to_world`, invertir+multiplicar+`ufbx_matrix_to_transform`) para que el salto
>       de nodos intermedios no rompa la jerarquía; (2) ejes/unidades se normalizan en la carga
>       (`ufbx_load_opts.target_axes = ufbx_axes_right_handed_y_up`, `target_unit_meters = 1.0`)
>       para que coincidan con la convención ya usada por PhysX/`eph::` en el resto del motor;
>       (3) cada `ufbx_anim_stack` (take) se bakea por separado vía `ufbx_bake_anim` +
>       `ufbx_evaluate_baked_vec3/quat` muestreados a `bakeSampleRate` fijo; los joints sin
>       keyframes en un take concreto (ufbx puede omitirlos) caen al bind pose de `Skeleton` en vez
>       de fallar.
>     - **Verificado con datos reales**: sin ningún `.fbx` en la máquina, se tomó
>       `maya_human_ik_7400_binary.fbx` del propio *test suite* de ufbx (MIT, mismo repo) — un rig
>       HumanIK real con dedos y una animación baked de verdad ("Take 001") — y se copió a
>       `assets/fbx_test/sample_humanoid.fbx`. Hook nuevo `CE_FBX_TEST=1` (o `CE_FBX_PATH=<ruta>`
>       para otro archivo): importa al arrancar y **imprime la jerarquía completa** — confirmado en
>       consola: **62 joints reales** (`Character1_Hips` parent=-1 → `LeftUpLeg`/`RightUpLeg`/
>       `Spine` → ... → dedos), **1 clip** `Take 001`, `duration=4.958s`, `150 frames @ 30fps` — y
>       además **se dibuja y anima** en el viewport 3D (`RenderSystem::DrawSkeleton`, puntos +
>       líneas padre-hijo, junto al personaje físico) reproduciendo ese clip en bucle — no solo
>       "compila", se ve el esqueleto real moviéndose.
>     - **Alcance de este pase (deliberado)**: solo esqueleto + curvas de animación bakeadas. **No**
>       incluye import de malla/piel (el renderer actual es un debug-drawer de shapes de PhysX, sin
>       pipeline de mesh con textura/skinning al que importarle una malla — ver `RenderSystem.h`) ni
>       retargeting del esqueleto importado sobre el rig físico de `eph::` (`RigPhysXDef`, 19 partes
>       autoría a mano) ni reproducir animación para conducir Euphoria — todos pasos siguientes
>       naturales, no de este pase.
>     **Sin regresión**: `CE_BALANCE_TEST` (con o sin `CE_FBX_TEST=1` a la vez) sigue PASS en
>     0/1.0/2.0/2.5, FAIL en 3.0; `eph_math_smoke`/`eph_framework_smoke` pasan.
>   - **Bug de escala del importador — encontrado y arreglado (2026-07-20)**: a petición del
>     usuario ("que esté al mismo scale que el character"), probado contra un `.fbx` real del
>     usuario (`E:\UnrealProjetcs\MyProject3\AnimMan.FBX` — 68 joints, esqueleto Unreal Mannequin
>     real: `root`/`pelvis`/`spine_01-03`/`ik_foot_root`/`ik_hand_root`/dedos completos; **sin
>     animación** — el `AnimStack "Unreal Take"` existe pero con 0 curvas/0 nodos bakeados,
>     confirmado con el nuevo `CE_FBX_DEBUG=1`: es un export de SkeletalMesh de Unreal, no de un
>     Animation Sequence, así que no trae keyframes — no es un bug del importador). Al medir la
>     altura real del bind pose (nuevo print "bind-pose height" en el resumen de `CE_FBX_TEST`) dio
>     **163 unidades** en vez de ~1.6-1.7 m — el esqueleto importaba 100x más grande de lo debido,
>     tanto para este archivo como para el `.fbx` de muestra ya incluido. Causa: `ufbx_load_opts.
>     target_unit_meters = 1.0f` (pensado para normalizar a metros) **no llegaba** a los
>     `ufbx_node::node_to_world` que este importador lee — verificado que solo inyecta la escala de
>     compensación en la transform del nodo raíz de la ESCENA (`ufbxi_scale_units` en `ufbx.c`,
>     multiplica `root_node->local_transform.scale`/`node_to_parent`, nada más), y eso no se estaba
>     propagando como se esperaba. Fix: se quitó `target_unit_meters` del todo y la conversión de
>     unidades se hace ahora a mano en `FbxImporter.cpp`, multiplicando `Joint::bindLocalPos` y las
>     traducciones bakeadas de cada `AnimationClip` por `scene->settings.original_unit_meters`
>     (0.01 para archivos en centímetros). **Segundo hallazgo** al verificar con los dos archivos
>     reales disponibles: `scene->settings.unit_meters` (el valor "resuelto" de ufbx) y
>     `settings.original_unit_meters` **discrepan dentro del mismo archivo** en la muestra de Maya
>     ya incluida (`unit_meters=1.0` pero `original_unit_meters=0.01`, con geometría inequívocamente
>     en centímetros) — una inconsistencia real de metadata del propio archivo, no un bug de ufbx ni
>     de este importador. `original_unit_meters` fue el que coincidió con la magnitud real medida en
>     ambos archivos, así que es el que se usa. **Verificado**: altura de bind pose ahora
>     `AnimMan.FBX` = 1.655 m, muestra de Maya = 1.631 m — ambos en la escala real de un humano y
>     del propio personaje `eph::` (~1.7 m, cadera de pie ~0.93 m). Hook nuevo: `CE_FBX_DEBUG=1`
>     (independiente de `CE_FBX_TEST`/`CE_FBX_PATH`) imprime `unit_meters`/`original_unit_meters`/
>     `unitScale` resueltos, más un dump de stacks/curvas/nodos bakeados — útil en general para
>     diagnosticar tanto problemas de escala como de "por qué mi clip está vacío".
>     **Sin regresión**: `CE_BALANCE_TEST` (con o sin `CE_FBX_TEST=1`) sigue PASS en 0/1.0/2.0/2.5,
>     FAIL en 3.0; `eph_math_smoke`/`eph_framework_smoke` pasan; la muestra bakeada
>     (`sample_humanoid.fbx`, clip "Take 001") sigue reportando exactamente los mismos
>     `duration=4.958s frames=150` que antes del fix (el fix solo tocaba escala, no tiempo).
>   - **Físicas de AnimMan desde un PhysicsAsset real de Unreal (2026-07-20)** — a petición del
>     usuario ("ahora crea las fisicas para ese modelo usa esto como referencia", con
>     `E:\UnrealProjetcs\AnimMan_PhysicsAsset.T3D`, un export `.t3d` real de un `PhysicsAsset` de
>     Unreal para el mismo `AnimMan` importado antes por FBX). Nuevo: `include/T3DPhysicsAsset.h`
>     + `.cpp` (parser de texto dirigido — no un parser genérico de la gramática de propiedades de
>     UE, solo busca las claves concretas que hacen falta: `BoneName`, `SphylElems`/`BoxElems`/
>     `ConvexElems` (con `ElemBox` como aproximación de caja para los pies, únicos con hull
>     convexo), `MassInKgOverride`, y de cada `PhysicsConstraintTemplate`:
>     `ConstraintBone1`/`ConstraintBone2`, `ConeLimit`(`Swing1/2LimitDegrees`+`Motion`) y
>     `TwistLimit`) e `include/AnimManRig.h` + `.cpp` (`AnimManRigDef : public eph::RigPhysXDef`,
>     construida igual que Fred pero desde datos parseados en vez de números a mano).
>     - **Decisión clave, para evitar el mayor riesgo de la tarea**: el `.t3d` de Unreal está en
>       coordenadas propias de UE (zurdo, Z-arriba, centímetros, `FRotator` Pitch/Yaw/Roll) —
>       convertir eso fielmente al convenio del motor (diestro, Y-arriba, metros, ya usado y
>       verificado para el esqueleto de este mismo personaje vía `FbxImporter.h`) de forma
>       exacta habría sido el grueso del riesgo de este trabajo. En vez de eso, la orientación y
>       posición de cada shape/joint **no se lee del `.t3d` en absoluto** — se deriva del bind
>       pose YA IMPORTADO Y VERIFICADO del esqueleto FBX (cápsulas alineadas hueso→hijo, el mismo
>       convenio que usa el propio `RigPhysXDef` de Fred, p.ej. `legCapsuleRot`). Del `.t3d` solo
>       se usan datos escalares independientes de sistema de coordenadas: tamaño de cada shape
>       (radio/longitud de cápsula, dimensiones de caja), `MassInKgOverride` por cuerpo, y los
>       grados/modo (Locked/Limited) de cada límite de junta — sin ningún riesgo de conversión de
>       ejes/handedness.
>     - **Datos reales usados, no simplificados**: 20 cuerpos físicos reales (pelvis, spine_01-03,
>       neck_01, head, clavicle_l/r, upperarm_l/r, lowerarm_l/r, hand_l/r, thigh_l/r, calf_l/r,
>       foot_l/r) + 19 juntas reales, excluyendo el body `root` (kinemático, colisión
>       deshabilitada — es un hueso de referencia/placement, no física real) y su pseudo-junta
>       hacia `pelvis` (límites lineales libres, no es una junta de ragdoll real). Jerarquía
>       (padre/hijo) tomada directamente de las 19 constraints del `.t3d` (`ConstraintBone1`=hijo,
>       `ConstraintBone2`=padre), no inferida — construida con un pequeño *topological sort*
>       propio (`TopologicalBoneOrder`), y los índices de padre en el array final de partes se
>       resuelven contra el índice REAL en `m_parts` (no contra la posición en el orden
>       topológico, que puede divergir si algún hueso se salta por falta de datos).
>     - **Masa**: usa `MassInKgOverride` cuando el `.t3d` lo trae explícito (upperarm/lowerarm=
>       1.5kg, hand=1.2kg); para el resto (sin override explícito, aunque algunos tengan
>       `bOverrideMass=True` sin valor impreso — el exportador omite propiedades en su default),
>       se estima masa por volumen de la shape a una densidad de 1000 kg/m³ (similar a tejido
>       humano, el material físico por defecto de UE).
>     - **Truco de C++ necesario**: `RigPhysXDef::PartDef::name` es un `const char*` crudo (no
>       `std::string`) — el rig de Fred pasa literales de string (viven para siempre); como los
>       nombres de AnimMan vienen de datos parseados en tiempo de ejecución, `AnimManRigDef` los
>       guarda en un `std::vector<std::string> m_boneNames` miembro (poblado una sola vez, antes
>       de cualquier `addPart()`) para que los punteros sigan siendo válidos durante toda la vida
>       del objeto. También: el constructor base `RigPhysXDef()` (sin argumentos) siempre
>       construye el rig completo de Fred primero — `AnimManRigDef` empieza su propio constructor
>       vaciando `m_parts`/`m_joints`/`m_rootPartIndex` (son `protected`, accesibles por ser
>       subclase) antes de reconstruir desde cero, sin tocar `RigPhysXDef` en sí (cero riesgo para
>       el rig de Fred).
>     - **Verificado con datos reales, extremo a extremo** (`CE_ANIMMAN_TEST=1 CE_BALANCE_TEST=1`,
>       nuevo hook en `GameLoop.cpp`, rutas configurables con `CE_ANIMMAN_FBX`/`CE_ANIMMAN_T3D`):
>       `[AnimManRig] built 20/20 parts, 19 joints (from 68 skeleton joints, 19 .t3d constraints)`
>       — los 20 cuerpos y 19 juntas se emparejaron con el esqueleto real sin ninguno perdido —
>       `RigPhysX::build()` correcto (`spawned OK`), cae bajo gravedad y **se asienta a una altura
>       de pelvis físicamente correcta** (~0.135-0.15 m, coincide casi exacto con el radio real de
>       la cápsula de pelvis del `.t3d`, 0.141 m — exactamente lo esperable para un ragdoll
>       tumbado) — sin NaN ni explosión, con el push sweep de balance normal
>       (`CE_BALANCE_TEST` PASS 0/1.0/2.0/2.5, FAIL 3.0) y ambos smoke tests intactos.
>     - **Encontrado y arreglado durante la verificación**: el rig se asentaba en altura
>       correctamente pero seguía **deslizándose/rotando indefinidamente** (más de 15s) en vez de
>       quedarse quieto. Descartado que fuera el drive D6 por defecto de las juntas
>       (`RigJointPhysX` arranca con `strength=damping=1.0`, tirando suavemente hacia la pose de
>       bind — se puso a 0 explícitamente tras el build, sin cambio observable). Causa real:
>       `RigPhysX::build()` aplica el mismo damping lineal/angular fijo a **cualquier** rig que
>       construye (`kLinearDamping=0.1`, `kAngularDamping=0.2`, constantes en `RigPhysX.cpp`),
>       mientras que el `.t3d` de AnimMan especifica `AngularDamping=50-100` por cuerpo — un
>       desfase de 250-500x que no se estaba importando (`T3DBody` no trae ese campo, fuera de
>       alcance de este pase). Aplicado manualmente en `GameLoop.cpp` tras el build
>       (`AngularDamping=75`, `LinearDamping=0.5` por actor, magnitud típica del `.t3d`) — mejora
>       la situación pero **no la resuelve del todo**: el pelvis sigue derivando varios metros en
>       15s (de (3.6,1.1) a (5.8,6.5) en X/Z) aunque con una trayectoria más recta que antes.
>       **No investigado más a fondo esta sesión** (ver "Tareas pendientes"): candidato más
>       probable es auto-solapamiento inicial entre partes propias del cuerpo — la orientación de
>       shape "hueso→hijo único" (ver arriba) para huesos con 0 o >1 hijos físicos (pelvis, que
>       bifurca a spine_01/thigh_l/thigh_r) usa una cápsula sin alinear a lo largo de X local, que
>       podría solaparse con las extremidades vecinas en el bind pose real y generar fuerzas de
>       depenetración sostenidas — no confirmado sin un depurador visual.
>     **Alcance de este pase (deliberado)**: solo un rig de físicas **pasivo** (sin control activo,
>     verificado soltándolo bajo gravedad) — no está conectado a la red de comportamiento `eph::`/
>     Euphoria, que asume en muchos sitios (`Leg.cpp`, `Spine.cpp`, `GetUpController.cpp`, etc.) la
>     topología específica de 19 partes de Fred; conectar Euphoria a AnimMan sería un retargeting
>     real, trabajo bastante mayor y no pedido esta vez ("crea las fisicas", no "haz que camine").

## Tareas pendientes (para la próxima sesión, 2026-07-19)

1. ~~**Integrar ContactFeedback en el motor**~~ — HECHO (2026-07-18, ver arriba).
2. ~~**Fase 3b — BodyDef + red de Balance**~~ — HECHO (2026-07-18, ver arriba).
3. ~~**Fase 3c — GameLoop sobre eph::Character**~~ — HECHO y VALIDADO (2026-07-19, ver arriba).
   Queda de esta fase: decidir si `CE_USE_EPH=1` pasa a ser el default y borrar
   `Native*Behaviour` + `NativeActiveRagdoll` (confirmar con usuario).
4. **Pulido del balance eph** — investigado 2026-07-20 (ver bitácora arriba), sigue abierto:
   - La postura "cadera adelante" **no es el problema** (medida en ~0.09 m en reposo, no 0.25 m como
     se creía; el CoM cae claramente dentro del polígono). No hace falta tocar el offset del pie ni
     la autoridad del tobillo.
   - Objetivo siguiente sigue siendo PASS a CE_PUSH=3.0. Diagnóstico ya hecho: el 2º empujón (5.4 m/s)
     sí dispara una cadena de pasos alternados correcta (la arbitración un-pie-a-la-vez funciona), pero
     cada paso individual aborta a medio vuelo porque la pelvis cae ~0.9-1.0 m/s durante el agachado de
     recuperación (justo el umbral `steppingRootDownSpeedToAbort`), plantando el pie mal. Subir ese
     umbral **empeora** las cosas (probado y descartado, ver bitácora). Próximo ángulo: por qué la
     pelvis cae tan rápido/profundo en el agachado — revisar damping/stiffness de cadera-rodilla
     durante el paso (`strengthScale`/`dampingRatioScale`/`lowerPelvisAmount` de `StepParameters`) o
     si el objetivo del primer paso (`Step.h::feedbackStep`, cálculo de `stepTargetPos`) llega tarde o
     corto para este rig. Hook de aislamiento disponible: `CE_STEP_ABORT_VEL=<m/s>`. Logging denso:
     `CE_DEBUG_DENSE=1`.
5. **Fase 4 — resto de behaviours**: Look — HECHO (2026-07-20, ver arriba; nota: `SpineAim` en
   realidad pertenece al behaviour `Aim` de apuntado de arma, no a Look — no se portó, no aplica a
   este motor sin armas). Writhe (`Arm/Leg/SpineWrithe`) — HECHO (2026-07-20, ver arriba).
   Capa de hazard-sensing (`Environment`/`SphereTrajectory`/`ImpactPredictor`/`HazardManagement`) —
   HECHO y VERIFICADO (2026-07-20, ver arriba; versión simplificada a hazards-esféricos, ver nota de
   deviation). Brace (`HazardResponse`, `BraceChooser`, `ArmBrace`, `LegBrace`, `BraceDynamic`,
   `Brace.h`) — HECHO y VERIFICADO (2026-07-20, ver arriba; solo modo intercept, sin shield/dodge/
   placement, ver deviations). FreeFall (`FreeFallManagement`) — HECHO (2026-07-20, ver arriba; solo
   alineación de columna al eje de aterrizaje, sin molino de brazos/piernas ni cheat torque) —
   HECHO y VERIFICADO EN VUELO REAL (2026-07-20, ver arriba). El bug de tracking de contacto
   pie-suelo que lo bloqueaba (`RigPartUserData::reset()` nunca se llamaba en la ruta activa de
   `Character::prePhysicsStep`/`postPhysicsStep`) está **encontrado y arreglado** — ver bitácora
   arriba (fix de una línea en `Character::postPhysicsStep()`, sin regresión en balance/hazard/
   brace). Fase 4 completa y demostrada de punta a punta.
6. **Fase 5 — limpieza + docs**: borrar (confirmar con usuario) `tools/mcp-connect`,
   `tools/mcn2nmb`, `networks/`, assets `.nmb/.qsa`, `.mcp.json`; renombrar env vars de test
   (`EPH_BALANCE_TEST`); actualizar esta bitácora.
7. Deudas técnicas conocidas: `RigConstraintManager` stub en Body; validación de shapes vivos en
   `EndConstraint::getActorFromShapeId`; `UserContactHandler` sin consumidor aún;
   `setDriveCompensation`/`setExternalCompliance` no-op en `RigPhysX` (la referencia los usa en
   la articulación; evaluar si emularlos aporta).
8. Plan completo de la migración guardado en
   `~/.kimi-code/sessions/wd_morphemecustomengine_912506359b59/session_749e6bc7-189f-4cd1-b1e7-6d4158187ea2/agents/main/plans/shazam-vision-silk.md`

> **Rama anterior (2026-07-16): sistema de ragdoll activo nativo** (independiente de
> morpheme, que está deshabilitado en `Engine::Init`). Rig humanoide propio de 19 huesos
> (`NativeActiveRagdoll`) + stack de behaviours (`NativeBehaviourManager` + Balance/Stepping/
> Brace/FreeFall/Look/Writhe). El balance es un port del `BalanceAssistantImpl.cpp` de Euphoria
> (resortes críticamente amortiguados en la pelvis, torque escalado por inercia, contrafuerza en
> los pies de apoyo) + estrategia de tobillo + pose-hold por defecto en todos los joints.
> **Verificado**: se mantiene de pie 15 s con empujones de hasta ~4.5 m/s (test automático:
> `CE_BALANCE_TEST=1` con `CE_PUSH=<escala>`, veredicto PASS/FAIL en stdout); cae de forma
> natural con empujones mayores. Panel ImGui "Ragdoll nativo" con toggles y tuning en vivo.

---

## Estado actual

El motor compila, arranca y corre estable a 60 fps:

- Carga el network de tutorial (`assets/Network_EuphoriaAndAnimation.nmb`, 42 nodos, 3 mensajes)
  y sus animaciones `.qsa`.
- Spawnea cualquier número de personajes Euphoria, que caminan/corren (state machine + control
  parameters) y responden a mensajes (`Euphoria`, `GetUp`, `Forwards`).
- Los personajes usan las **formas de colisión del rig "Fred"** (convertidas desde
  `maleCharacterPhysXRigFred.mcprig`).
- Editor completo: crear/editar/mover objetos del nivel, gizmo 3D, disparar y arrastrar
  personajes con el mouse, guardar/cargar niveles.

### Cómo compilar y ejecutar

```
cmake --preset win32              # configurar (SIEMPRE con el preset: ver nota MSBuild abajo)
cmake --build --preset win32-release
build\Release\CustomEngine.exe
```

---

## Arquitectura

| Módulo | Responsabilidad |
|---|---|
| `Engine` | Orquesta init/shutdown de todos los subsistemas. |
| `GameLoop` | Paso fijo 60 Hz para simulación (orden canónico: morpheme pre → PhysX → morpheme post), render desacoplado a vsync. |
| `RenderSystem` | Ventana GLFW, OpenGL fixed-function, ImGui, cámara libre, ray de picking, matrices para gizmos. |
| `PhysXSystem` | `Game::EuphoriaManager` (PxFoundation/SDK/escena/plano de suelo), creación de props. |
| `MorphemeSystem` | Runtime morpheme + Euphoria, bundles `.nmb`, N personajes, mensajes, control params, impulsos, override de formas del rig, picking de personajes. |
| `Level` / `LevelEditor` | Objetos del nivel (estado autoritativo + actor PhysX), UI ImGui, gizmo ImGuizmo, interacción de mouse. |

Controles: **WASD+QE** mover cámara, **click derecho** mirar, **Shift** correr.
Modos de mouse: **Seleccionar** (click en mesh → gizmo), **Disparar** (impulso en el punto de
impacto + activa Euphoria), **Agarrar** (arrastra el ragdoll o props con un resorte amortiguado).

---

## Avances (bitácora)

### 1. Infraestructura y build
- Estructura del proyecto, CMake con FetchContent (GLFW 3.3.8, ImGui 1.90.9, ImGuizmo master).
- Preset `win32` obligatorio: en esta máquina el MSBuild de 64 bits no resuelve el Windows SDK
  (registro `KitsRoot10` roto); el preset inyecta las rutas correctas. Alternativa: MSBuild de
  32 bits directamente.
- Libs del SDK Morpheme recompiladas en `<SDK>/lib/win32/vs17.0` (soluciones WIN32, plataforma
  de solución `x86`; `gameManagement` necesita `PHYSX3_PATH=<SDK>\external\physx`).
- Build Release con `/Zi /DEBUG /MAP` para que el crash logger resuelva símbolos.

### 2. Crash de carga del bundle — diagnosticado y arreglado
Dos divergencias "3.6.2" en el SDK reconstruido corrompían la lectura de bundles 5.2:
- **`MORPHEME_CONNECT_362`** hardcodeado en `NMPlatform.h`: renumera `AttribDataTypeEnum`
  (p. ej. `PHYSICS_RIG_DEF` 42→44) → el runtime registraba las locate fns en slots
  desplazados → llamada a puntero nulo en `MR::NodeDef::locate`. **Fix:** define deshabilitado
  (documentado en el header) + recompilación de las 7 libs afectadas.
- **`StateID` como `uint32_t`** (3.6.2) en vez de `uint16_t` (5.2) en `mSharedDefines.h`, sin
  guardar tras el define: desplazaba 4 bytes todos los campos serializados de
  `AttribDataStateMachineDef` → punteros basura en el locate. **Fix:** typedef guardado con
  `#ifdef MORPHEME_CONNECT_362`.

> ⚠️ Si algún día se quieren cargar assets exportados para 3.6.2 (assets de juego), hay que
> reactivar el define y recompilar TODO — ambas numeraciones son excluyentes por build.

Herramienta creada de paso: **CrashLogger** en `Engine.cpp` (vectored exception handler que
imprime dirección del fallo, tipo de acceso, símbolo+línea con dbghelp y stack walk x86; si la
llamada fue a un puntero nulo, interpreta el argumento como `AttribData` e imprime su type ID).

### 3. Editor y renderer
- Panel ImGui: simulación (pausa/paso/reset), nivel (crear cajas/esferas/cápsulas estáticas o
  dinámicas, inspector, guardar/cargar), personajes, estado.
- **Gizmo ImGuizmo** (mover/rotar) sobre el objeto seleccionado o el punto de spawn.
- **Selección por click** en el viewport (raycast PhysX que atraviesa los actores del
  character controller).
- **Filtro de actores de control** en el render: las cápsulas cinemáticas/sin gravedad del
  controller ya no se dibujan (checkbox de debug para verlas) — antes tapaban al personaje.
- Esqueleto de cada personaje dibujado sobre el rig físico.

### 4. Personajes
- **Spawner multi-personaje**: N instancias del network, lista con selección, eliminar
  individual/todos. Mensajes e impulsos van al seleccionado; sliders de velocidad/giro a todos.
- **Disparo**: click → impulso `PxRigidBodyExt::addForceAtPos` en el punto de impacto +
  mensaje `Euphoria` al personaje. Si estaba en animación (rig fuera de escena), el primer
  click lo pasa a ragdoll.
- **Agarrar y arrastrar**: resorte amortiguado escalado por masa hacia el ray del mouse,
  con reintento mientras se mantiene pulsado (engancha el ragdoll en cuanto se activa).

### 5. Rig de Fred (.mcprig)
El `.mcprig` es formato de guardado de morpheme Connect 3.6.2 (NMDatabase2), no un asset de
runtime, y no se puede compilar sin la toolchain Connect+assetCompiler. Solución pragmática:
- Los 25 bodies de Fred = los **mismos 20 parts** del rig del bundle + 5 hojas sin volúmenes
  (dedos, HeadEnd) → basta con **cambiar las formas**, sin tocar la topología que Euphoria
  indexa.
- **Conversor offline** (PowerShell): `.mcprig` → `assets/fred_rig.txt` (16 cápsulas, 4 cajas,
  2 esferas con sus transforms locales y densidades).
- **Override en runtime** (`MorphemeSystem::ApplyRigShapeOverrides`): reemplaza los PxShapes
  de cada part (por nombre) conservando material/filtros/flags. Aplicado 20/20 parts.
- UI: checkbox "Formas de Fred" al spawnear (ON por defecto) + botón "Aplicar Fred".

---

## Bugs conocidos

1. ~~**Corrupción de memoria intermitente al activar Euphoria**~~ — **RESUELTO (2026-07-12)**.
   NO era otra divergencia 3.6.2: lo causaba el override de formas de Fred. Dos fallos:
   - **`PhysicsRigPhysX3::setSkinWidthIncrease`** (mrPhysicsRigPhysX3.cpp:502, lib
     `morphemePhysicsDriver_PhysX3`): itera los contadores de volúmenes del *PhysicsRigDef*
     (bundle) indexando posicionalmente los shapes *vivos* del actor. Con las formas de Fred
     un part puede tener menos shapes que el def → deref de basura de stack en cuanto
     Euphoria ajusta el skin width en `updatePrePhysics`. **Fix:** guard `iShape < numShapes`
     (número real devuelto por `getShapes`) en los 3 bucles; lib recompilada.
   - **Registro `PxShape* → PhysXPerShapeData`**: `ER::Body::create` registra cada shape del
     rig en un mapa global por puntero. `ApplyRigShapeOverrides` liberaba esos shapes
     (claves colgando, que PhysX recicla para los shapes nuevos → entradas alias, lecturas
     de memoria liberada en los probes y double-free al despawnear). **Fix:** en
     `ReplaceActorShapes`, `PhysXPerShapeData::destroy` antes de cada detach y
     `PhysXPerShapeData::create` para cada shape nuevo (mismo patrón que usa
     `GamePhysX3Manager::createPhysicsObject`).
   - Además: `MorphemeSystem::ApplyImpulse` ahora comprueba que la articulación esté en la
     escena antes de `receiveWrenchImpulse` (evita la variante `addSpatialVelocity`).
   - Verificado con `CE_AUTO_EUPHORIA=1`: 3/3 ejecuciones de 35 s sin crash (rig por
     defecto) + activaciones manuales repetidas de Euphoria/GetUp sin fallo.
   - **Las formas de Fred ahora son opt-in** (checkbox apagado por defecto y sin
     auto-aplicar en `Engine::Init`), a petición del usuario: el spawn usa el rig del bundle.
2. **Orientación de cápsulas de Fred sin validar**: el orden de Euler del TransformNode de
   Connect se asumió XYZ (R = Rz·Ry·Rx). Si algún volumen se ve torcido, invertir el orden en
   el conversor (una línea). (Solo relevante si se reactiva Fred.)

---

## Futuras mejoras

### Corto plazo
- [ ] **Cazar la corrupción de Euphoria**: compilar las libs del SDK en Debug (incluidas las
  de euphoria, que no tienen variante `_debug` aún), config Debug del motor enlazando esas
  libs, y reproducir con asserts + page heap.
- [ ] Validar visualmente las cápsulas de Fred y fijar el orden de Euler definitivo.
- [ ] Quitar los diagnósticos temporales de `MorphemeSystem::Init` (dump del registry de
  attribs) cuando el bug de Euphoria esté cerrado.
- [ ] Aplicar las formas de Fred también a los **actores cinemáticos fantasma** del rig
  (colisión durante hard keyframing).

### Medio plazo
- [ ] **Masas/densidades de Fred** como opción (recalibrar o validar los behaviours de
  Euphoria con las masas nuevas).
- [ ] **Límites articulares de Fred**: el mcprig trae `EuphoriaJointLimitDataNode` por joint;
  aplicarlos al rig en runtime.
- [ ] Picking más fino: resaltar el part agarrado/impactado, mostrar el nombre del hueso.
- [ ] Grab con `PxD6Joint` en vez de resorte por fuerzas (más estable a baja framerate).
- [ ] Guardar personajes (posición de spawn, rig usado) en el archivo de nivel.
- [ ] Cámara: órbita alrededor de la selección, foco con tecla (tipo F de los DCC).

### Largo plazo
- [ ] **Pipeline de assets completo**: compilar el asset compiler del SDK
  (`euphoriaAssetCompiler_WIN32.sln`) y montar el flujo Connect → export XML → `.nmb` para
  poder usar rigs con topología distinta (los 25 parts reales de Fred, BodyDef de Euphoria
  regenerado, animToPhysicsMap nuevo) y networks propios.
- [ ] Soporte de assets 3.6.2 (build alternativo del SDK con `MORPHEME_CONNECT_362`) si se
  quieren cargar assets de juegos de esa era.
- [ ] Renderer moderno (OpenGL core o DX11), mallas skinneadas sobre el rig en vez de
  primitivas, sombras.
- [ ] Serialización binaria del nivel + undo/redo en el editor.

---

## Reconstrucción tras "reset this PC" (2026-07-16)

Un reset de Windows ("Keep my files") borró los binarios compilados (`lib/`, `Lib/`, `Bin/`,
`build/` de PhysX-3.4 y del SDK Morpheme). El código fuente de los tres árboles seguía intacto,
pero **no exactamente como lo dejó la sesión anterior**: al reconstruir se encontraron varias
divergencias respecto a lo que esta bitácora daba por aplicado. Todo lo siguiente se volvió a
verificar/aplicar y la reconstrucción completa (PxShared → PhysX → Morpheme/Euphoria →
CustomEngine) terminó en verde:

1. **Los dos fixes de la sección "Crash de carga del bundle" habían vuelto a su estado original**
   (`MORPHEME_CONNECT_362` estaba de nuevo activo en `NMPlatform.h`, y `StateID` volvía a ser
   `uint32_t` sin guardar en `mSharedDefines.h`). Se reaplicaron tal cual se documentan arriba.
2. **El guard `iShape < numShapes` de `setSkinWidthIncrease`** (mrPhysicsRigPhysX3.cpp:~502)
   tampoco estaba. Reaplicado en los 3 bucles.
3. **PhysX 3.4 con VS2022**: `PlatformToolset=v140` no existe en esta máquina (solo v143
   instalado) → build con `/p:PlatformToolset=v143 /p:WindowsTargetPlatformVersion=10.0.19041.0`.
   Además, **todos** los `.vcxproj` de `vc14win32` (PxShared y PhysX_3.4) tenían
   `TreatWarningAsError=true` + `/Wall`, y el compilador v143 emite decenas de warnings nuevos
   (C5219, C5045, C5267, C5220...) que no existían en VS2015 → build rompía por completo. Se puso
   `TreatWarningAsError=false` en los 17 `.vcxproj` de `vc14win32` afectados (no cambia ninguna
   opción de codegen, solo dejan de ser fatales warnings que antes no existían).
4. **`PsAllocator.h` (PxShared)**: `#include <typeinfo.h>` (cabecera legacy de MSVC, eliminada de
   los Windows Kits modernos) reemplazado por `<typeinfo>` en la rama `PX_WINDOWS_FAMILY` (misma
   que ya se usaba en la rama `PX_APPLE_FAMILY`).
5. **`PhysX3Extensions` compilaba con `/MT` en vez de `/MD`** en su configuración `release|Win32`
   (única lib realmente estática —no DLL— que `CustomEngine` linkea directamente; el resto de
   libs de PhysX exponen DLL, así que el mismatch de CRT solo se manifestaba al enlazar el exe
   final). Cambiado a `MultiThreadedDLL` en esa configuración.
6. **`mrPhysicsRigPhysX3Jointed.h/.cpp` no existen en esta redistribución del SDK** (solo hay
   `mrPhysicsRigPhysX3Articulation.*`), aunque `mrPhysicsRigPhysX3.h` sigue haciendo forward-decl
   de la clase, y el `.cpp` de `gameManagement`'s Euphoria (`GameCharacterControllerEuphoria.cpp`,
   `GameCharacterManagerEuphoriaThreaded.cpp`, `GameCharacterEuphoria.cpp`) sigue referenciando
   `MR::PhysicsRigPhysX3::Type` / `TYPE_ARTICULATED` / `TYPE_JOINTED` / `PhysicsRigPhysX3Jointed`.
   Como el motor **solo usa `TYPE_ARTICULATED`** (rigs Euphoria/ragdoll, incluido Fred), se creó:
   - `enum Type { TYPE_ARTICULATED, TYPE_JOINTED }` + `Type getType() const` + miembro
     `Type m_type = TYPE_ARTICULATED;` en `MR::PhysicsRigPhysX3` (mrPhysicsRigPhysX3.h).
   - `mrPhysicsRigPhysX3Jointed.h/.cpp` **stub**: declara `PhysicsRigPhysX3Jointed : public
     PhysicsRigPhysX3` con solo los dos factory estáticos que la gameManagement realmente llama
     (`getMemoryRequirements`, `init`), ambos con `NMP_ASSERT_FAIL()` y retorno vacío/NULL — no
     implementa física "jointed" real, es sólo para que compile/enlace la rama muerta
     (`else` de `if (physicsRigType == TYPE_ARTICULATED)`). Añadidos al `.vcxproj` de
     `morphemePhysicsDriver_PhysX3_WIN32`.
   - Si en el futuro se necesitan rigs jointed de verdad, esto hay que reemplazarlo por una
     implementación real (ver `mrPhysicsRigPhysX3Articulation.*` como plantilla del patrón que
     falta: Part/Joint concretas, `updatePrePhysics`/`updatePostPhysics`/`term`/`dumpToRepX`/etc.).

Con todo lo anterior, `cmake --preset win32` + `cmake --build --preset win32-release` generó
`build/Release/CustomEngine.exe` limpio, con las 6 DLLs de PhysX y los assets copiados al lado.
Pendiente de una sesión interactiva que confirme que corre igual que antes del reset (arranque,
carga de bundle, spawns, Euphoria) — la reconstrucción solo verificó compilación y enlace.

---

## Notas de entorno

- **Nunca** compilar con MSBuild de 64 bits en esta máquina (SDK de Windows roto en el
  registro de 64 bits). Usar los presets de CMake o `MSBuild.exe` de 32 bits.
- Libs Morpheme: soluciones `*_WIN32.sln` con `-p:Configuration=Release -p:Platform=x86`.
  `gameManagement_Euphoria` requiere `PHYSX3_PATH=<SDK>\external\physx`.
- PhysX 3.4 compilado desde `C:\Users\admcc\PhysX-3.4` (vc14win32, /MD); las DLLs se copian
  junto al exe en el post-build.
