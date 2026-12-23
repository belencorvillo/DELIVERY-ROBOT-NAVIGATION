# DELIVERY-ROBOT-NAVIGATION

Robot repartidor autónomo en una urbanización: localización con filtro de Kalman extendido,
planificación de trayectorias y control reactivo entre peatones que caminan.
Simulado en **Apolo** y programado en **MATLAB**.

Trabajo de la asignatura *Guiado y Navegación de Robots* (Máster en Automática y Robótica, UPM,
curso 2026/27). Usa el mismo escenario y las mismas coordenadas que el trabajo de IA
[DELIVERY-ROBOT-AI](https://github.com/belencorvillo/DELIVERY-ROBOT-AI).

![Urbanización](docs/urbanizacion.png)

## 1. El problema

Un Pioneer3AT (tracción diferencial) recoge paquetes en la **paquetería** y los lleva a la
puerta de las **6 casas** de una urbanización. Para llegar tiene que:

1. **Saber dónde está** aunque la odometría acumule error → EKF con balizas reflectantes
   vistas por un láser LMS100.
2. **Encontrar el camino** entre la paquetería, la calle y las casas → planificador sobre un
   mapa de ocupación.
3. **Seguir el camino** pasando por un **portón estrecho** → controlador de waypoints.
4. **No chocar** con lo que no está en el mapa: un contenedor, un coche aparcado y
   **cuatro personas que caminan** por las aceras y cruzan la calle → control reactivo con
   ultrasonidos.

La misión del demostrador final: se le da una lista de casas (p. ej. `[4 1 5]`), el robot
decide el orden, sale por el portón, entrega en cada puerta y vuelve a la paquetería.

| Bloque de la asignatura | Peso | Dónde se resuelve |
|---|---|---|
| Localización y calibración | 50 % | `calibracion/`, `localizacion/` |
| Control reactivo | 20 % | `control/` |
| Planificación | 20 % | `planificacion/`, `mapa/` |
| Reparto de roles | 10 % | memoria (PDF) |

## 2. Arquitectura

```mermaid
flowchart LR
    subgraph APOLO["Apolo (simulador)"]
        W["Mundo<br/>urbanizacion.xml"]
    end

    subgraph MATLAB
        CFG["config_urbanizacion<br/>(geometría única)"]
        GEN["generar_xml"]
        SIM["sim_paso<br/>robot + peatones"]
        SEN["sensores_leer"]
        EKF["EKF<br/>localizacion/"]
        MAP["mapa_ocupacion<br/>espacio C"]
        PLAN["planificador<br/>planificacion/"]
        CTRL["seguimiento + reactivo<br/>control/"]
        MIS["misión<br/>orden de casas"]
    end

    CFG --> GEN --> W
    CFG --> MAP --> PLAN
    MIS --> PLAN
    W -- "odometría, balizas,<br/>láser, ultrasonidos" --> SEN
    SEN -- "odometría + balizas" --> EKF
    SEN -- "ultrasonidos + odometría" --> CTRL
    EKF -- "pose estimada" --> CTRL
    PLAN -- "waypoints" --> CTRL
    CTRL -- "v, w" --> SIM
    SIM -- "apoloMoveMRobot<br/>apoloPlace (peatones)" --> W
```

Es una **arquitectura híbrida** (Tema 2): la parte deliberativa (mapa + planificador) da los
waypoints y la parte reactiva corrige sobre la marcha con lo que ven los sensores.

### Principios

- **Una sola fuente de verdad.** Toda la geometría (casas, paredes, balizas, rutas de los
  peatones, sensores del robot) está en `entorno/config_urbanizacion.m`. De ahí salen el XML de
  Apolo, el mapa del planificador y las figuras. Si cambia algo, se regenera todo.
- **Un solo sitio avanza el mundo.** `sim_paso(sim, v, w)` mueve el robot, mueve a los peatones
  y refresca Apolo cada `dt = 0.1 s`. El resto de módulos solo leen sensores y deciden `(v, w)`.
- **El robot no hace trampas.** `sensores_leer` devuelve también la posición real (`z.real`),
  pero solo se usa para calibrar y medir errores, nunca como entrada del EKF ni del control.
- **El planificador no lo sabe todo.** El mapa de ocupación solo contiene lo estático conocido
  (vallas, casas, paquetería, tablón). El contenedor, el coche y las personas los tiene que
  resolver el control reactivo.

### Interfaces entre módulos

| Módulo | Función | Estado |
|---|---|---|
| Entorno | `cfg = config_urbanizacion()`, `generar_xml(cfg)` | Hecho |
| Simulación | `sim = sim_iniciar(...)`, `[sim, ok] = sim_paso(sim, v, w)`, `z = sensores_leer(sim)` | Hecho |
| Peatones | `peatones_crear`, `peatones_paso`, `peatones_colocar` | Hecho |
| Mapa | `M = mapa_ocupacion(cfg)` → `M.ocupado`, `M.cspace` | Hecho |
| Teleoperación | `datos = teleop(...)` → guarda todos los sensores en `datos/` | Hecho |
| Calibración | → `calibracion/parametros.mat`: `odom.cd`, `odom.cb` (Q) y `sens.R` | Hecho |
| Localización | `[x, P] = ekf_paso(x, P, odo_ant, odo_act, balizas, cfg, Q, R)` | Por hacer |
| Planificación | `wps = planificar(M, origen, destino)` | Por hacer |
| Control | `[v, w, est] = control_paso(pose, wps, z, est, cfg)` | Hecho (falta probarlo con el EKF) |
| Misión | `demostrador.m`: bucle completo con varias entregas | Por hacer |

Los pasos para completar lo que falta están en [GUIA.md](GUIA.md).

## 3. El entorno

Unidades en metros y radianes. Origen en el centro del tablón de la paquetería; la calle va a
lo largo del eje X.

| Elemento | Dónde | Para qué |
|---|---|---|
| Paquetería | recinto x ∈ [−2, 0.8], y ∈ [−2, 1.2]; el robot sale de (0, −0.6) mirando a +x | Recogida |
| Portón | pared este de la paquetería, y ∈ [−1.0, −0.2] (0.8 m) | Paso estrecho |
| Calle | x ∈ [1, 18.5], eje en y = −0.6; aceras en y ≈ 1.4 y y ≈ −2.6 | |
| Casas `casa_0…5` | x = 5, 9, 13 al norte y al sur; punto de entrega 0.5 m delante de la puerta | Destinos |
| Balizas `LM1…LM8` | farolas en los bordillos, 2 en la paquetería y 1 al fondo de la calle | Localización |
| Contenedor y coche | en la calzada | Obstáculos que el planificador no conoce |
| `Persona1…4` | acera norte, acera sur, paso de cebra (x = 4) y un bucle que cruza en x = 13 y 15.5 | Obstáculos dinámicos |

**Robot**: Pioneer3AT con láser LMS100 en `[0.1 0 0.4]` y 8 ultrasonidos alrededor
(frente, diagonales a ±0.5 y ±1 rad, laterales y trasero).

**Peatones**: recorren su ruta a 0.5–0.8 m/s, esperan en los extremos y ceden el paso: si el
robot está a menos de 0.75 m de su siguiente posición, se quedan quietos.

## 4. Puesta en marcha

Requisitos: Windows, Apolo (instalado en `C:\Program Files\Apolo`) y MATLAB (probado en R2026a).

1. **Apolo**: `File > Load world XML` → `entorno/urbanizacion.xml` → botón **Run** (▶) de la
   ventana del mundo. Apolo no acepta el fichero como argumento: hay que cargarlo desde el menú.
2. **MATLAB**, desde la raíz del repo:
   ```matlab
   startup_proyecto        % añade las carpetas y las funciones de Apolo al path
   demo_entorno            % el robot sale por el portón y la gente pasea
   datos = teleop();       % conducir con las flechas y guardar todos los sensores
   ```
3. Tras cambiar `entorno/config_urbanizacion.m`: `generar_xml`, cerrar la ventana del mundo en
   Apolo y volver a cargar el XML.

Uso típico del simulador:

```matlab
sim = sim_iniciar('peatones', 1:4, 'sorpresa', true);   % 'pose', 'tiempo_real', 'refrescar'
while ...
    z = sensores_leer(sim);            % odometría, balizas, láser, ultrasonidos
    [v, w] = ...;                      % EKF + planificación + control
    [sim, ok] = sim_paso(sim, v, w);   % ok = false si el robot choca
end
```

`sim_iniciar('peatones', [], 'sorpresa', false)` deja el mundo vacío, para calibrar.
`'tiempo_real', true` hace que la simulación vaya a velocidad real, para grabar el vídeo.

## 5. Estructura del repositorio

```
├── startup_proyecto.m        añade todo al path
├── entorno/                  geometría, generador del XML, XML de Apolo, dibujo del mapa
├── simulacion/               sim_iniciar, sim_paso, sensores_leer, peatones, obstáculos sorpresa
├── mapa/                     rejilla de ocupación, inflado, conversión mundo <-> celda
├── herramientas/             teleop (conducir y registrar), demo_entorno
├── calibracion/              Q y R: calibración y validación
├── localizacion/             (por hacer) EKF
├── planificacion/            (por hacer) planificador
├── control/                                                seguimiento de waypoints y control reactivo
├── resultados/               datos y figuras de los ensayos (se suben a git)
├── datos/                    .mat de las pruebas (no se suben a git)
└── docs/                     figuras
```

## 6. Detalles de Apolo que conviene saber

- `apoloPlace(obj, pos, or)` falla con 3 argumentos (la función de Apolo comprueba
  `nargin==4`). Hay que llamarla siempre con el mundo: `apoloPlace(obj, pos, or, '')`.
- Las varianzas de la odometría y de los sensores dependen de los números de matrícula del
  `WorldInfo`. Con las matrículas a 0, la odometría sale **sin ruido**.
- Los prismas (casas, contenedor, coche) se definen con coordenadas absolutas: su "posición" en
  Apolo es un desplazamiento, `[0 0 0]` = en su sitio.
- `apoloGetLaserLandMarks` solo devuelve las balizas visibles, así que el vector de medidas
  cambia de tamaño en cada paso. El ángulo va en el marco del láser.
- Si `apoloMoveMRobot` devuelve 0, el robot ha chocado y se queda en la última posición libre.
- Apolo va unas 25 veces más rápido que el tiempo real si no se le frena.

## 7. Equipo

| Miembro | Rol |
|---|---|
| | |
| | |
| | |
