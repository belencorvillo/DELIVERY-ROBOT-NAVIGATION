function T = probar_estima(varargin)
%PROBAR_ESTIMA ¿Hasta dónde llega el robot guiado solo por la odometría?
%   probar_estima()             5 rondas de 6 entregas, calle despejada
%   probar_estima('n', 2)       otro número de rondas
%   probar_estima('datos', S)   no simula: repite el análisis de unas señales
%                               guardadas (datos.senales de un .mat anterior)
%
%   Es lo que hace la predicción del EKF sin ninguna baliza: se integran el
%   avance d y el giro beta de cada paso (Apolo primero gira y luego avanza) y se
%   propaga P con la Q de calibrar_odometria. No se usa la x-y de la odometría
%   directamente, porque Apolo la desplaza en la dirección REAL del robot.
%   Cada ronda acaba al completar las 6 casas, o en el primer trayecto en el que
%   el robot toca algo o no llega en 90 s.
%   Se guarda en resultados/estima/. El ruido de Apolo es aleatorio, así que los
%   números cambian de una vez a otra.
op = inputParser;
op.addParameter('n', 5);
op.addParameter('datos', {});
op.addParameter('p', config_control());
op.parse(varargin{:});
o = op.Results;

cfg = config_urbanizacion();
S = o.datos;                                   % una celda por ronda
if isempty(S)
    q = load(fullfile(cfg_raiz(), 'calibracion', 'parametros.mat')).odom;
    S = cell(1, o.n);
    for i = 1:o.n
        S{i} = ronda(cfg, q, o.p);
        fprintf('ronda %d/%d: %d pasos\n', i, o.n, size(S{i}, 1));
    end
end

T = table();
for i = 1:numel(S)
    D = S{i};
    ep = vecnorm(D(:, 2:3) - D(:, 5:6), 2, 2);
    ea = abs(rad2deg(angulo(D(:, 4) - D(:, 7))));
    meta = cfg.recogida;                       % ¿acabó la última vuelta?
    completa = D(end, 8) == numel(cfg.casas) && D(end, 9) == 2 && D(end, 10) == 0 ...
        && norm(D(end, 5:6) - meta(1:2)) < 0.15;
    T = [T; table(i, completa, D(end, 8) - 1, D(end, 9), D(end, 10), ...
        sum(vecnorm(diff(D(:, 2:3)), 2, 2)), max(ep), max(ea), D(end, 11), ...
        'VariableNames', {'ronda', 'completa', 'casa', 'tramo', 'choques', ...
        'distancia', 'error_pos_max', 'error_ang_max', 'sigma_pos_final'})]; %#ok<AGROW>
end
disp(T);

fig = figure('Name', 'Solo odometría', 'Position', [80 80 900 380]);
ax = axes(fig);  hold(ax, 'on');  grid(ax, 'on');
nom = cell(1, numel(S));
for i = 1:numel(S)
    D = S{i};
    s = [0; cumsum(vecnorm(diff(D(:, 2:3)), 2, 2))];
    plot(ax, s, 100*vecnorm(D(:, 2:3) - D(:, 5:6), 2, 2), 'LineWidth', 1.3);
    nom{i} = sprintf('ronda %d', i);
    if ~T.completa(i), nom{i} = [nom{i} ' (falla)']; end
end
yline(ax, 5, 'k--');                           % error que aguanta el control
legend(ax, [nom {'límite probado del control'}], 'Location', 'northwest');
xlabel(ax, 'distancia recorrida (m)');  ylabel(ax, 'error de posición (cm)');

datos = struct('senales', {S}, 'tabla', T, 'columnas', {{'t', 'x', 'y', 'theta', ...
    'x_est', 'y_est', 'theta_est', 'casa_mas_1', 'tramo', 'choques', 'sigma_pos', 'sigma_ang'}});
m = struct('rondas', height(T), 'completas', nnz(T.completa), ...
    'distancia_min', min(T.distancia), 'error_pos_max', max(T.error_pos_max), ...
    'error_ang_max', max(T.error_ang_max));
guardar_experimento('estima', 'solo_odometria', datos, m, o.p, fig);
end

% ------------------------------------------------------------------------
function D = ronda(cfg, q, p)
% Las 6 casas seguidas, sin corregir nunca la pose. Una fila por paso
y = cfg.calle_eje_y;
sim = sim_iniciar('peatones', [], 'sorpresa', false, 'refrescar', false);
z = sensores_leer(sim);
x = z.real;  odo = z.odometria;  P = zeros(3);   % la salida se conoce
D = [];  choques = 0;
for c = 1:numel(cfg.casas)
    e = cfg.casas(c).entrega;
    rutas = {[1.6 y; e(1) y; e], [e(1) y; 1.6 y; cfg.recogida]};
    for tramo = 1:2
        est = struct('p', p);
        for k = 1:ceil(90 / cfg.sim.dt)
            z = sensores_leer(sim);
            % Avance (negativo marcha atrás) y giro del paso
            dx = z.odometria(1:2) - odo(1:2);
            b  = angulo(z.odometria(3) - odo(3));
            d  = norm(dx) * sign(dx * [cos(z.odometria(3)); sin(z.odometria(3))]);
            odo = z.odometria;
            % Predicción del EKF
            t = x(3) + b;
            F = [1 0 -d*sin(t); 0 1 d*cos(t); 0 0 1];
            G = [cos(t) -d*sin(t); sin(t) d*cos(t); 0 1];
            P = F*P*F' + G*diag([q.cd*d, q.cb*b].^2)*G';
            x = [x(1) + d*cos(t), x(2) + d*sin(t), angulo(t)];

            [v, w, est] = control_paso(x, rutas{tramo}, z, est, cfg);
            D(end+1, :) = [z.t z.real x c tramo choques ...
                sqrt(P(1,1) + P(2,2)) sqrt(P(3,3))]; %#ok<AGROW>
            if strcmp(est.estado, 'FIN'), break; end
            [sim, ok] = sim_paso(sim, v, w);
            choques = choques + ~ok;
        end
        if ~strcmp(est.estado, 'FIN') || choques > 0, return; end
    end
end
end

function r = cfg_raiz()
r = fileparts(fileparts(mfilename('fullpath')));
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end