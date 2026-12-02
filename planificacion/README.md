# Planificación (próxima reunión) — 20 %

Interfaz propuesta: `wps = planificar(M, origen, destino)` con `M = mapa_ocupacion();`

- Buscar sobre `M.cspace` (ya inflado con el semiancho del robot + 5 cm). A* o Dijkstra (Tema 8);
  comparar con Voronoi o Fast Marching (Tema 9), que van mejor en el portón.
- Reducir y suavizar los waypoints antes de pasarlos al control.
- Destinos: `cfg.recogida` y `cfg.casas(i).entrega` (con `cfg.casas(i).yaw_entrega`).
- Misión con varias casas: elegir el orden (la más cercana primero, o probar las permutaciones:
  solo hay 6 casas).
