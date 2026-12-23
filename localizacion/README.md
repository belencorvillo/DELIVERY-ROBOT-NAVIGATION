# Localización — EKF (próxima reunión) — parte del 50 %

Interfaz propuesta: `[x, P] = ekf_paso(x, P, odo_ant, odo_act, balizas, cfg, Q, R)`

- Predicción con el incremento de odometría (avance d y giro β), como en
  `TRABAJO_GUIADO/EjemploFiltroExtendidoKalma.txt`.
- **Q cuadrática**: `q = load('parametros.mat').odom;  Q = diag([(q.cd*d)^2, (q.cb*b)^2]);`
- **Solo d y β de la odometría**, nunca la dirección de su x-y: Apolo la mueve en la dirección
  REAL del robot (sin ruido) y usarla sería hacer trampa. `d = norm(Δxy)` (negativo marcha
  atrás), `b = Δθ` normalizado.
- Apolo gira y luego avanza: `t = x(3) + b;  x = [x(1)+d*cos(t); x(2)+d*sin(t); t]`, con
  `F = [1 0 -d*sin(t); 0 1 d*cos(t); 0 0 1]` y `G = [cos(t) -d*sin(t); sin(t) d*cos(t); 0 1]`,
  de modo que `P = F*P*F' + G*Q*G'`. Está programado en `calibracion/validar_odometria.m`.
- **Modelo de observación nuevo** (obligatorio, el ejemplo solo usa ángulo): distancia + ángulo
  a cada baliza visible de `z.balizas` (posiciones en `cfg.balizas`), teniendo en cuenta que el
  láser está en `cfg.robot.laser_pos`. H(k) se apila según las balizas que se vean.
- Normalizar ángulos a [−π, π]; descartar medidas con la distancia de Mahalanobis (Tema 5).
- Probar con `datos = teleop();` y comparar con `datos.real`.
- Experimentos para la memoria: P(0|0), Q y R (×0.1 / ×10), número y posición de balizas
  (basta con quitar filas de `cfg.balizas`).
