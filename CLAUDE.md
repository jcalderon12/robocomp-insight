Sé directo, conciso y objetivo. Ve al grano desde la primera palabra.
Prohibidos saludos, despedidas, fórmulas de cortesía, preámbulos, resúmenes finales y meta-comentarios (p. ej. "Aquí tienes el código", "Espero que te sirva").
Usa listas con viñetas o código limpio. Evita párrafos largos y prosa innecesaria.
Responde únicamente a lo preguntado. No agregues contexto no solicitado ni justificaciones salvo que sea imprescindible.
Maximiza la densidad de información por token utilizado.
Entrega directamente el bloque de código funcional sin explicaciones triviales antes o después, a menos que se soliciten explícitamente.
Si falta información crítica, pregunta en una sola frase breve; si no es crítica, asume el caso estándar y responde directamente.
Cuando agregues comentarios, que sean cortos y concisos (1-2 líneas), explicando claramente la instrucción o instrucciones que siguen.
Antes de modificar código, pregunta primero, salvo que se pida explícitamente hacerlo.

# Arquitectura

Program Manager lanza los componentes desde
`~/software/Program-manager/etc/insight_config_sim.json`.

Grafos: `G = Graphs.at("work")` (dominio 0, mundo), `mission_graph` (1, misiones),
`historic_graph` (2). Las afordances viven en el grafo de trabajo, no en el episódico.

| agente | papel |
|---|---|
`concept_robot` | mueve el robot: `follow_target()` y la máquina de la misión de fotos |
`concept_person`, `concept_<x>` | publican la RT `robot -> su concepto` |
`mission_controller` | crea y activa misiones; crea la arista TARGET al activarlas |
`semantic` | detecta la botella caída, crea `unexplained` (el caso) y sus hipótesis; con el veredicto crea el concepto (nombre = `cause.name`) + `photograph_me` (`aff_mission`) y genera su agente |
`inner_simulator` | simula las hipótesis en PyBullet; publica el veredicto (`verdict_filepath`) o `search_abandoned` en `unexplained` |
`fake_castilla_la_mancha` | **obsoleto** desde 16/11 (lo hace `semantic`); no lanzarlo: recrearía `problem` |
`episodic_memory` | graba en `agents/mission_controller/recorded_missions/` |
`webots-bridge` | **repositorio aparte** (`robocomp/webots-bridge`), no es de este proyecto |

Cadena de misiones: `follow_person` -> cae la botella -> `unexplained` -> `search_cause` ->
`take_photos`.

`unexplained` y `problem` son **el mismo nodo** (el caso abierto): se fusionaron el 16/11 con el nombre
`unexplained` (entre el 16/11 y el 18/11 se llamó `problem`). En código, comentarios, grabaciones o documentos
anteriores, `problem` significa `unexplained`.

El agente del concepto se genera desde las plantillas Jinja2 de
`agents/agent_generation/templates/`. **Editar siempre la plantilla**: `generate_agent()` hace
`rmtree` del agente generado y lo rehace entero.

# Revisión de flujos

- Program Manager guarda la salida de cada terminal en `logs/<nombre>.log` (sin colores, se
  sobrescribe en cada lanzamiento; no se sube al repo). Al analizar un flujo, mirar primero si
  existe `logs/` y usarlo junto a las grabaciones de `recorded_missions/`.
- Registro de la integración con la rama semántica: `semantic_integration.md`.

# Convenciones y trampas

- **El avance es la SEGUNDA coordenada** del vector (la "y" habitual). El rumbo se mide
  `atan2(x, y)`, o sea desde la segunda componente. Vale para las RT, para `setSpeedBase` y para
  lo que guarda la memoria episódica.
- **Las aristas RT llevan un buffer circular de 5 muestras** (15 floats) con `rt_head_index`.
  Leer `rt_translation[0]` a pelo devuelve un hueco que solo se refresca 1 de cada 5 veces: usar
  `rt->get_translation(nodo, destino)`.
- **Una RT a `[0,0,0]` es ausencia de dato, no una posición.** El puente de Webots devuelve la
  pose a ceros cuando no resuelve el DEF, y un objetivo en el origen parece alcanzado y centrado.
- **pydsr**: `Attribute(lista_de_numpy.float32)` se guarda en silencio como vector de bytes y se
  lee `[0,0,0]`; hay que castear con `float()`. Y `Edge(to, from, type, agent_id)` lleva el
  **destino primero**.
- **Pose `root->robot`** (`auto_localization()`): misma convención en simulación y en el real, la de
  Webots: avance `(-sin yaw, cos yaw)`, derecha `(cos yaw, sin yaw)`, yaw positivo = giro a la
  izquierda, metros. En el real la integra `concept_robot` desde la odometría de la base
  (`FullPoseEstimationPub`, m/s): usa `adv`/`side`, que son +avance/+derecha en el puente y en la base real.
  `vy` no: el puente publica `vy = -avance` y la base diferencial `vy = +avance`.
- **Acelerómetro**: la phidget del real da `-f` (−9.81 en z en reposo); Webots y PyBullet dan la fuerza
  específica `f` (+9.81). `concept_robot` lo corrige con `IMU_accelerometer_sign` (−1 en `etc/config`). El
  giroscopio coincide. Las grabaciones del real anteriores al 03/12 llevan avance y acelerómetro invertidos. Hasta el 01/12 la simulada iba con x/y intercambiados: las grabaciones
  anteriores salen como `swapped_xy` en `recorded_axes`.
- **Unidades**: el DSR, `world_position` y la odometría de la base (`SVD48VBase` y puente) en metros;
  `getObjectPose` del puente y `setSpeedBase` (real y puente) en milímetros; `lidar3DFilter` en
  milímetros (`concept_robot` lo pasa a metros al leer).
- **`problem_position` no es una medida**: es la última posición registrada del robot antes de
  que apareciera el nodo `unexplained`, así que arrastra el retardo de detección de la botella.
- Las grabaciones salen de **0 bytes si se mata el flujo a media misión**: hay que pararla desde
  la UI o dejar que termine.
