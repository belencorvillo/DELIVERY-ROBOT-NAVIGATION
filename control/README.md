# Control — 20 %

Hecho y probado con la pose real. Falta repetir el reparto con la pose del EKF y las rutas del
planificador.

## Uso

```matlab
est = [];                               % [] al empezar CADA ruta nueva
while isempty(est) || ~strcmp(est.estado, 'FIN')
    z = sensores_leer(sim);
    [v, w, est] = control_paso(pose, wps, z, est, cfg);
    sim = sim_paso(sim, v, w);
end
```

- `pose`: `[x y theta]` **en fila**. Si el EKF guarda el estado en columna, pasad `x'`.
- `wps`: Nx2 en metros. El último punto debe ser exactamente `cfg.casas(i).entrega`: a más de
  10 cm, el robot no se orienta hacia la puerta.
- La ruta debe cruzar el portón centrada (y = −0.6).
- Error de pose admitido: sin fallos en los ensayos hasta 5 cm y 2°.

## Ficheros

| Fichero | Qué hace |
|---|---|
| `control_paso.m` | Función principal: máquina de estados que une seguimiento y reactivo |
| `config_control.m` | Todos los parámetros |
| `seguir_waypoints.m` | Control combinado de distancia y ángulo |
| `detectar_frontal.m`, `elegir_lado.m`, `bordear.m` | Control reactivo con ultrasonidos |
| `ajustar_seguidor.m`, `ajustar_reactivo.m` | Barridos de parámetros |
| `probar_seguidor.m`, `probar_reactivo.m` | Rutas y escenarios sueltos |
| `probar_reparto.m` | Las 6 entregas con obstáculos y peatones |
| `probar_error_pose.m`, `probar_porton.m` | Tolerancia al error de localización |
| `probar_estima.m` | Guiado solo con la odometría, sin balizas |

Los ensayos se guardan en `resultados/`.
