function T = probar_reparto(orden, varargin)
%PROBAR_REPARTO Reparto completo, sin reiniciar, con peatones, contenedor y coche.
%   probar_reparto()             las 6 casas en orden: ir, entregar y volver
%   probar_reparto([2 5 0])      solo esas casas, en ese orden
%   probar_reparto([], 'p', p)   con otros parámetros
%   probar_reparto([], 'tiempo_real', true)
%
%   Sale una fila por trayecto (tramo 1 = ida, 2 = vuelta). Se guarda en
%   resultados/reparto/: las señales, el resumen y la figura del recorrido.
if nargin < 1 || isempty(orden), orden = 0:5; end
op = inputParser;
op.addParameter('p', config_control());
op.addParameter('tiempo_real', false);
op.parse(varargin{:});
o = op.Results;
T_MAX = 180;                                   % [s] simulados por trayecto

cfg = config_urbanizacion();
y = cfg.calle_eje_y;
sim = sim_iniciar('peatones', 1:numel(cfg.peatones), 'sorpresa', true, ...
    'tiempo_real', o.tiempo_real);
T = table();
S = [];                                        % t x y theta v w tramo holgura
E = {};                                        % estado en cada paso
for c = orden
    e = cfg.casas(c + 1).entrega;
    rutas = {[1.6 y; e(1) y; e], [e(1) y; 1.6 y; cfg.recogida]};
    for tramo = 1:2
        est = struct('p', o.p);                % ruta nueva
        ini = size(S, 1) + 1;
        choques = 0;
        for k = 1:ceil(T_MAX / cfg.sim.dt)
            z = sensores_leer(sim);
            [v, w, est] = control_paso(z.real, rutas{tramo}, z, est, cfg);
            S(end+1, :) = [z.t z.real v w tramo ...
                holgura_robot(z.real, cfg, true, sim.peatones)]; %#ok<AGROW>
            E{end+1, 1} = est.estado; %#ok<AGROW>
            if strcmp(est.estado, 'FIN'), break; end
            [sim, ok] = sim_paso(sim, v, w);
            choques = choques + ~ok;
        end
        q = ini:size(S, 1);
        seg = @(s) cfg.sim.dt * nnz(strcmp(E(q), s));
        fila = table(c, tramo, strcmp(est.estado, 'FIN'), S(end, 1) - S(ini, 1), ...
            min(S(q, end)), choques, seg('ESPERAR'), seg('BORDEAR'), seg('RETROCEDER'), ...
            'VariableNames', {'casa', 'tramo', 'llega', 'tiempo', 'holgura_min', ...
            'choques', 'esperando', 'bordeando', 'retrocediendo'});
        disp(fila);
        T = [T; fila]; %#ok<AGROW>
    end
end

fig = figure('Name', 'Reparto', 'Position', [80 80 1000 560]);
ax = axes(fig);
dibujar_urbanizacion(cfg, ax);
h = plot(ax, S(:, 2), S(:, 3), 'k-', 'LineWidth', 1);
nom = {'robot'};
for s = {'ESPERAR', 'BORDEAR', 'RETROCEDER'; 'rs', 'g.', 'm.'}
    q = strcmp(E, s{1});
    if any(q)
        h(end+1) = plot(ax, S(q, 2), S(q, 3), s{2}, 'MarkerSize', 7); %#ok<AGROW>
        nom{end+1} = lower(s{1}); %#ok<AGROW>
    end
end
legend(ax, h, nom, 'Location', 'southeast');
title(ax, sprintf('%d de %d trayectos, %d choques', nnz(T.llega), height(T), sum(T.choques)));

datos = struct('senales', S, 'estado', {E}, 'trayectos', T, ...
    'columnas', {{'t', 'x', 'y', 'theta', 'v', 'w', 'tramo', 'holgura'}});
m = struct('trayectos', height(T), 'llegan', nnz(T.llega), 'choques', sum(T.choques), ...
    'holgura_min', min(T.holgura_min), 'tiempo', S(end, 1), 'esperando', sum(T.esperando), ...
    'bordeando', sum(T.bordeando), 'retrocediendo', sum(T.retrocediendo));
guardar_experimento('reparto', 'reparto', datos, m, o.p, fig);
end