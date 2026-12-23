# Guía de trabajo: lo que queda, paso a paso

El entorno ya está hecho (ver [README](README.md)). Quedan calibración, localización,
planificación, control, integración, vídeo y memoria. Los pasos van en orden: cada uno usa lo
que sale del anterior. Marcad las casillas a medida que avancéis.

**Entrega: 12 de enero a las 15:30 en Moodle.**

Aunque lo hagáis los tres juntos, la memoria tiene que decir **quién se ha responsabilizado de
qué** (es el 10 % de la nota y las notas pueden ser individuales). Apuntad un responsable por
bloque en la tabla del final del README.

---

## Paso 0. Preparación (los tres, 30 min)

- [ ] Clonar el repo y abrir MATLAB en su raíz. Ejecutar `startup_proyecto`.
- [ ] Poner **las tres matrículas** en `cfg.matriculas` (`entorno/config_urbanizacion.m`).
- [ ] `generar_xml`, cerrar la ventana del mundo en Apolo, `File > Load world XML`, **Run**.
      Comprobar que en la vista 3D aparecen las tres `R.Number`.
- [ ] `datos = teleop('peatones', [], 'sorpresa', false, 'tiempo_real', true);`, clic en la
      figura y conducir 20 s con las flechas (`espacio` para, `q` termina). Después,
      `max(abs(datos.odometria - datos.real))`: si no es cero, hay ruido. El error es de
      centímetros, así que en el dibujo las líneas roja y negra casi coinciden.
- [ ] Commit y push del XML con las matrículas. **A partir de aquí nadie toca las matrículas**:
      si cambian, cambia el ruido y hay que repetir la calibración.

---

## Paso 1. Calibrar la odometría → Q(k)

Fichero: `calibracion/calibrar_odometria.m`

- [ ] Mundo vacío y robot en la calle, con espacio:
      `sim = sim_iniciar('peatones', [], 'sorpresa', false, 'pose', [2 -0.6 0]);`
- [x] **Avance**: rectas a 0.1–0.6 m/s, 1000 pasos por velocidad. En cada paso, comparar el
      incremento de `z.odometria` con el de `z.real`.
- [x] **Giro**: giros en el sitio a 0.1–1 rad/s, igual con el ángulo.
- [x] Calcular el sesgo y la desviación del error **en proporción al paso** (no depende de la
      velocidad): `cd = 0.0493` y `cb = 0.0152`.
- [x] Construir Q cuadrática: `Q = diag([(cd*d)^2, (cb*β)^2])`, con d y β el avance y el giro
      de cada paso. Solo vale para `dt = 0.1 s`. La lineal `diag([kd*|d|, kb*|β|])` del ejemplo
      se descartó: a 0.6 m/s predice la mitad de la varianza real.
- [x] Validarla en repartos reales, con datos que no se usan en el ajuste:
      `calibracion/validar_odometria.m`.

## Paso 2. Calibrar los sensores → R(k)

Fichero: `calibracion/calibrar_sensores.m`

- [ ] **Láser en modo balizas**: robot quieto en la calle mirando hacia la baliza LM8
      (19.2, −0.6), a distancias de 2, 4, 6, 8 y 10 m (poses `[19.2-d, -0.6, 0]`).
      En cada distancia, 200 lecturas de `z.balizas`.
- [ ] Calcular la distancia y el ángulo verdaderos a partir de `z.real` y de la posición del
      láser en el robot (`cfg.robot.laser_pos`). Error = medida − verdad.
- [ ] Media y varianza del error en distancia y en ángulo. ¿Dependen de la distancia? Si sí,
      R tiene que depender de la distancia medida.
- [ ] **Ultrasonidos y nube láser**: robot frente a la fachada de una casa a varias
      distancias. Media y varianza. Sirve para el reactivo y para justificar qué sensor se usa.
- [ ] Guardar `Q` y `R` (o sus coeficientes) en `calibracion/parametros.mat`.
- [ ] Figuras: error frente a distancia, con barras de ±σ.

## Paso 3. Localización con EKF (el bloque más importante)

Fichero: `localizacion/ekf_paso.m` + `localizacion/probar_ekf.m`

- [ ] **Truco**: grabar primero 2–3 recorridos con `teleop` (con peatones) y desarrollar el
      EKF **sin Apolo**, leyendo los `.mat` de `datos/`. Se prueba mucho más rápido.
- [ ] Predicción: incremento de odometría entre dos muestras → d y β → modelo cinemático
      del ejemplo (`EjemploFiltroExtendidoKalma.txt`), con sus Jacobianas Φ(k) (la `Ak` del
      ejemplo) y la de la entrada (la `Bk`). Q y el modelo: ver `localizacion/README.md`.
- [ ] **Modelo de observación nuevo** (obligatorio): distancia **y** ángulo a cada baliza
      visible. Tener en cuenta que el láser está desplazado del centro del robot.
- [ ] H(k) y R(k) se construyen apilando las balizas que se ven en ese paso (2 filas por baliza).
- [ ] Normalizar las innovaciones de ángulo a [−π, π].
- [ ] Descartar medidas raras con la distancia de Mahalanobis (Tema 5).
- [ ] Probar en directo con teleoperación y comparar con `z.real`.
- [ ] **Experimentos para la memoria** (cada uno con su figura):
    - P(0|0) pequeña y grande, con la pose inicial bien y mal conocida.
    - Q y R multiplicadas por 0.1 y por 10.
    - Número de balizas: todas, la mitad, solo las de la paquetería (quitar filas de
      `cfg.balizas` y regenerar el XML).
    - Solo odometría frente a EKF.
- [ ] Figuras: trayectoria real frente a estimada, error en x, y, θ con la banda ±2σ de P(k|k),
      y la evolución de P.

## Paso 4. Planificación

Fichero: `planificacion/planificar.m`

- [ ] `M = mapa_ocupacion();` y buscar sobre `M.cspace` (ya inflado con el semiancho del robot).
- [ ] A* con 8 vecinos y heurística euclídea (Tema 8).
- [ ] Simplificar el camino: quitar los puntos intermedios que se ven entre sí en línea recta.
- [ ] Probar todas las rutas recogida ↔ casa y casa ↔ casa. Comprobar que **todas** pasan por
      el portón.
- [ ] Comparar con un segundo método (Voronoi o Fast Marching, Tema 9): longitud, distancia
      mínima a obstáculos y tiempo de cálculo.
- [ ] Misión con varias casas: elegir el orden (con 6 casas se pueden probar todas las
      permutaciones).
- [ ] Figuras: mapa con las rutas y tabla comparativa.

## Paso 5. Control

Ficheros: `control/seguir_waypoints.m`, `control/reactivo.m`

- [ ] **Seguimiento de waypoints**: control proporcional de distancia y ángulo al siguiente
      waypoint (Tema 2). Primero probarlo con `z.real` como pose; después con la del EKF.
      Límites: |v| ≤ 0.6 m/s, |w| ≤ 1 rad/s.
- [ ] **Reactivo**: con los ultrasonidos (y el láser si hace falta). Que se active cuando
      algo está más cerca de un umbral y devuelva el control al seguimiento cuando se libera.
- [ ] Escenarios de prueba (cada uno con figura):
    - Contenedor en mitad de la calle: bordearlo y volver a la ruta.
    - Coche aparcado junto a la acera.
    - Portón: cruzarlo centrado sin rozar.
    - Peatón cruzando por delante: pararse o esquivarlo.
- [ ] Ajustar umbrales y ganancias, y apuntar qué se probó para la memoria.

## Paso 6. Integración: el demostrador

Fichero: `demostrador.m` en la raíz

- [ ] Bucle completo: misión `[casas]` → orden → planificar → en cada paso
      `sensores_leer` → `ekf_paso` → `seguir_waypoints` + `reactivo` → `sim_paso`.
- [ ] En cada casa: parar en el punto de entrega, orientarse hacia la puerta, esperar 3 s.
- [ ] Al final, volver a la paquetería.
- [ ] Figura en directo: mapa, pose real, pose estimada con su elipse, waypoints y peatones.
- [ ] Probar varias misiones y repetir la que salga bien para el vídeo.

## Paso 7. Vídeo

- [ ] `sim_iniciar(..., 'tiempo_real', true)` para que vaya a velocidad real.
- [ ] Grabar la pantalla con Apolo y la figura de MATLAB a la vez (Win + Alt + R o
      la Herramienta Recortes).
- [ ] 2–3 minutos: salida por el portón, entrega con peatones cerca, esquiva del contenedor,
      vuelta. Subirlo (YouTube oculto o Drive) y poner el enlace en el PDF.

## Paso 8. Memoria (PDF, 20 páginas como máximo)

Tiene que incluir, como mínimo:

- [ ] Aplicación escogida y mapa.
- [ ] Calibración de la locomoción (paso 1).
- [ ] Sensores escogidos, para qué se usan y su calibración (paso 2).
- [ ] EKF: modelos cinemático y de observación, Jacobianas Φ(k) y H(k), y experimentos con
      P(0|0), Q y R (paso 3).
- [ ] Control reactivo y los experimentos de ajuste (paso 5).
- [ ] Planificador y sus pruebas (paso 4).
- [ ] Demostrador final (paso 6) y enlace al vídeo.
- [ ] **Reparto de roles** (obligatorio).

## Paso 9. Entrega

- [ ] ZIP con: todo el código MATLAB, `entorno/urbanizacion.xml`, el PDF y el vídeo.
- [ ] Comprobar en un ordenador limpio: clonar, cargar el XML, `startup_proyecto`,
      `demostrador`. Tiene que funcionar sin tocar nada.
- [ ] Subir a Moodle antes del **12 de enero a las 15:30**.
