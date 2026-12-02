function [sim, ok] = sim_paso(sim, v, w, dt)
%SIM_PASO Un periodo de simulación: robot + peatones + refresco.
%   [sim, ok] = sim_paso(sim, v, w)       -> usa cfg.sim.dt
%   [sim, ok] = sim_paso(sim, v, w, dt)
%     v: velocidad lineal [m/s], w: velocidad angular [rad/s]
%     ok = false si Apolo dice que el robot ha chocado.
%
%   Este es el ÚNICO sitio que hace avanzar el mundo. Localización, control y
%   planificación solo leen sensores (sensores_leer) y deciden (v, w).

if nargin < 4, dt = sim.cfg.sim.dt; end

ok = apoloMoveMRobot(sim.robot, [v, w], dt);

% Los peatones usan la posición REAL del robot solo para cederle el paso
real = apoloGetLocationMRobot(sim.robot);
sim.peatones = peatones_paso(sim.peatones, dt, real(1:2), sim.cfg);
peatones_colocar(sim.peatones);

if sim.refrescar, apoloUpdate(); end
sim.t = sim.t + dt;
% Apolo va mucho más rápido que el tiempo real: para grabar el vídeo se espera
if sim.tiempo_real
    espera = sim.t - toc(sim.reloj);
    if espera > 0, pause(espera); end
end
end
