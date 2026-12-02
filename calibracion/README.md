# Calibración (próxima reunión) — parte del 50 %

Objetivo: obtener **Q(k)** (odometría) y **R(k)** (sensores) para el EKF.

1. Poned las matrículas en `entorno/config_urbanizacion.m`, `generar_xml`, recargad Apolo.
2. Mundo vacío: `sim = sim_iniciar('peatones', [], 'sorpresa', false);`
3. **Odometría**: N rectas de longitud fija y N giros en el sitio; comparar el incremento de
   `z.odometria` con el de `z.real` → varianza por metro recorrido y por radián girado.
4. **Láser (balizas)**: robot quieto delante de una baliza a varias distancias, cientos de
   lecturas de `z.balizas` → sesgo y varianza en distancia y ángulo (¿dependen de la distancia?).
5. **Ultrasonidos / nube láser**: igual frente a una pared (casa o valla).
6. Guardad los resultados en `calibracion/parametros.mat` (Q y R) para que los cargue el EKF.
