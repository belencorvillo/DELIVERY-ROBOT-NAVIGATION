# Control (próxima reunión) — 20 %

Dos piezas, usando siempre la pose **estimada** por el EKF:

1. **Seguimiento de waypoints**: `[v, w] = seguir_waypoints(pose, wps)` (girar y avanzar, o
   control combinado de distancia y ángulo, Tema 2). Límites: |v| ≤ 0.6 m/s, |w| ≤ 1 rad/s.
2. **Control reactivo**: `[v, w] = reactivo(z.ultrasonidos, z.laser, v_ref, w_ref)`
   - Bordear el Contenedor y el Coche (no están en el mapa del planificador).
   - Cruzar el portón de la paquetería centrado (0.8 m, robot ~0.5 m).
   - Personas: pararse o esquivarlas (ellas también ceden el paso si el robot está a < 0.75 m).
   - Ultrasonidos en el orden de `cfg.robot.us_nombres` (frente, diagonales, laterales, trasero).
