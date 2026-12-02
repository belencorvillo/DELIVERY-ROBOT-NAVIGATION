# Localización — EKF (próxima reunión) — parte del 50 %

Interfaz propuesta: `[x, P] = ekf_paso(x, P, odo_ant, odo_act, balizas, cfg, Q, R)`

- Predicción con el incremento de odometría (avance d y giro β), como en
  `TRABAJO_GUIADO/EjemploFiltroExtendidoKalma.txt`.
- **Modelo de observación nuevo** (obligatorio, el ejemplo solo usa ángulo): distancia + ángulo
  a cada baliza visible de `z.balizas` (posiciones en `cfg.balizas`), teniendo en cuenta que el
  láser está en `cfg.robot.laser_pos`. H(k) se apila según las balizas que se vean.
- Normalizar ángulos a [−π, π]; descartar medidas con la distancia de Mahalanobis (Tema 5).
- Probar con `datos = teleop();` y comparar con `datos.real`.
- Experimentos para la memoria: P(0|0), Q y R (×0.1 / ×10), número y posición de balizas
  (basta con quitar filas de `cfg.balizas`).
