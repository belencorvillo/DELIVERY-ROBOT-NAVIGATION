# Calibración (próxima reunión) — parte del 50 %

Objetivo: obtener **Q(k)** (odometría) y **R(k)** (sensores) para el EKF.

1. Poned las matrículas en `entorno/config_urbanizacion.m`, `generar_xml`, recargad Apolo.
2. Mundo vacío: `sim = sim_iniciar('peatones', [], 'sorpresa', false);`
3. **Odometría**: `calibrar_odometria()` hace rectas y giros a varias velocidades y compara el
   incremento de `z.odometria` con el de `z.real`. La desviación del error es proporcional al
   paso → `Q = diag([(cd*d)^2, (cb*beta)^2])` (para `dt = 0.1 s`).
   `validar_odometria()` la comprueba en repartos reales.
4. **Láser (balizas)**: robot quieto delante de una baliza a varias distancias, cientos de
   lecturas de `z.balizas` → sesgo y varianza en distancia y ángulo (¿dependen de la distancia?).
5. **Ultrasonidos / nube láser**: igual frente a una pared (casa o valla).
6. Los resultados quedan en `calibracion/parametros.mat` (`odom.cd`, `odom.cb` y `sens.R`) para
   que los cargue el EKF.
