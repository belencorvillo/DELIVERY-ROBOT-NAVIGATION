%DEMO_ENTORNO Comprueba que el entorno funciona: el robot sale por el portón
%   y recorre la calle en lazo abierto mientras los peatones caminan.
%   Requisitos: Apolo abierto con entorno/urbanizacion.xml y en Run.
%   No es el demostrador final: solo prueba el mundo (sin EKF ni control).
%   Resultado esperado: el robot choca con el Contenedor en x ~ 6 m (no hay
%   control reactivo todavía) y se queda ahí mientras la gente pasea.

startup_proyecto;
sim = sim_iniciar('tiempo_real', true);
cfg = sim.cfg;

% Tramo 1: salir por el portón (recto 2 m); tramo 2: calle hasta x ~ 9 (recto)
tramos = [0.3 0  2.0/0.3;     % v, w, duración [s]
          0.4 0  6.5/0.4;
          0   0  5];          % parado viendo pasar a la gente

figure('Name', 'demo_entorno'); ax = dibujar_urbanizacion(cfg, gca);
h_real = plot(ax, nan, nan, 'k-', 'LineWidth', 1.5);
h_pe = plot(ax, nan, nan, 'mo', 'MarkerFaceColor', 'm', 'MarkerSize', 8);
tray = [];
for k = 1:size(tramos, 1)
    n = round(tramos(k, 3) / cfg.sim.dt);
    for i = 1:n
        [sim, ok] = sim_paso(sim, tramos(k, 1), tramos(k, 2));
        z = sensores_leer(sim);
        tray(end+1, :) = z.real; %#ok<SAGROW>
        set(h_real, 'XData', tray(:, 1), 'YData', tray(:, 2));
        pe = reshape([sim.peatones([sim.peatones.activo]).pos], 2, [])';
        set(h_pe, 'XData', pe(:, 1), 'YData', pe(:, 2));
        title(ax, sprintf('t = %.1f s  balizas vistas: %s  us frontal: %.2f m%s', sim.t, ...
            mat2str(z.balizas.id), z.ultrasonidos(1), repmat('  CHOQUE', 1, ~ok)));
        drawnow limitrate;
    end
end
