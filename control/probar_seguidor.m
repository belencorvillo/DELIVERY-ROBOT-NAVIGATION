function [m, datos] = probar_seguidor(ruta, varargin)
%PROBAR_SEGUIDOR Prueba el control en una ruta y guarda los datos.
%   probar_seguidor('recta')     8 m por el eje de la calle
%   probar_seguidor('zigzag')    esquinas de 90 grados
%   probar_seguidor('porton')    salir de la paquetería
%   probar_seguidor('vuelta')    entrar en la paquetería viniendo torcido
%   probar_seguidor('casa_0')    de la recogida a la entrega de una casa (0 a 5)
%   probar_seguidor('todas')     todas las anteriores
%
%   Opciones:
%     'p', p               parámetros (por defecto config_control)
%     'pose', 'odometria'  controla con la odometría en vez de con la pose real
%     'nombre', 'kw4'      etiqueta que se añade al nombre del ensayo
%     'tiempo_real', true  para verlo a velocidad normal
%     'peatones', [1 3]    qué peatones hay (por defecto ninguno)
%     'sorpresa', true     pone el contenedor y el coche (por defecto, no)
%     'pose0', [x y th]    otra pose de salida
%     'tmax', 30           segundos simulados como máximo (por defecto 180)
%
%   Cada prueba queda en resultados/control/, o en resultados/reactivo/ si hay
%   peatones u obstáculos sorpresa (ver guardar_experimento).
op = inputParser;
op.addParameter('p', config_control());
op.addParameter('pose', 'real');
op.addParameter('nombre', '');
op.addParameter('tiempo_real', false);
op.addParameter('peatones', []);
op.addParameter('sorpresa', false);
op.addParameter('pose0', []);
op.addParameter('dy', 0);              % desplaza la ruta hacia un lado [m]
op.addParameter('tmax', 180);
op.parse(varargin{:});
o = op.Results;

if strcmp(ruta, 'todas')
    for r = {'recta', 'zigzag', 'porton', 'vuelta', 'casa_0', 'casa_1', ...
             'casa_2', 'casa_3', 'casa_4', 'casa_5'}
        m = probar_seguidor(r{1}, varargin{:});
    end
    return
end

cfg = config_urbanizacion();
[pose0, wps] = ruta_prueba(ruta, cfg);
if ~isempty(o.pose0), pose0 = o.pose0; end
pose0(2) = pose0(2) + o.dy;   wps(:, 2) = wps(:, 2) + o.dy;
sim = sim_iniciar('peatones', o.peatones, 'sorpresa', o.sorpresa, 'pose', pose0, ...
                  'tiempo_real', o.tiempo_real);
est = struct('p', o.p);
n = ceil(o.tmax / cfg.sim.dt);
datos = struct('wps', wps, 'pose0', pose0, 't', nan(n, 1), 'real', nan(n, 3), ...
    'odometria', nan(n, 3), 'pose', nan(n, 3), 'u', nan(n, 2), 'k', nan(n, 1), ...
    'estado', {cell(n, 1)}, 'ultrasonidos', nan(n, numel(cfg.robot.us_nombres)), ...
    'holgura', nan(n, 1), 'choque', false(n, 1), ...
    'peatones', nan(n, 2*numel(sim.peatones)));      % x1 y1 x2 y2 ...

for i = 1:n
    z = sensores_leer(sim);
    pose = z.(o.pose);
    [v, w, est] = control_paso(pose, wps, z, est, cfg);
    datos.t(i) = z.t;            datos.real(i, :) = z.real;
    datos.pose(i, :) = pose;     datos.odometria(i, :) = z.odometria;
    datos.u(i, :) = [v w];       datos.k(i) = est.k;
    datos.estado{i} = est.estado;
    datos.ultrasonidos(i, :) = z.ultrasonidos(:)';
    datos.holgura(i) = holgura_robot(z.real, cfg, o.sorpresa, sim.peatones);
    datos.peatones(i, :) = reshape(vertcat(sim.peatones.pos)', 1, []);
    if strcmp(est.estado, 'FIN'), break; end
    [sim, ok] = sim_paso(sim, v, w);
    datos.choque(i) = ~ok;
end
for c = setdiff(fieldnames(datos)', {'wps', 'pose0'})      % quitar lo no usado
    datos.(c{1}) = datos.(c{1})(1:i, :);
end

m = metricas_ruta(datos, est);
modulo = 'control';
if ~isempty(o.peatones) || o.sorpresa
    modulo = 'reactivo';
    m.parado = cfg.sim.dt * nnz(strcmp(datos.estado, 'ESPERAR'));     % [s]
    m.paradas = nnz(diff([0; strcmp(datos.estado, 'ESPERAR')]) == 1);
    m.bordeando = cfg.sim.dt * nnz(strcmp(datos.estado, 'BORDEAR'));  % [s]
    m.retrocediendo = cfg.sim.dt * nnz(strcmp(datos.estado, 'RETROCEDER'));
end
nombre = ruta;
if ~strcmp(o.pose, 'real'), nombre = [nombre '_' o.pose]; end
if ~isempty(o.nombre), nombre = [nombre '_' o.nombre]; end
fig = figura_ruta(datos, cfg, nombre, o);
guardar_experimento(modulo, nombre, datos, m, o.p, fig);
fprintf(['%s: llega=%d, %.1f s, error lateral medio %.1f cm (max %.1f), ' ...
    'holgura min %.1f cm, choques %d, error final %.1f cm y %.1f grados\n'], ...
    nombre, m.llega, m.tiempo, 100*m.lateral_medio, 100*m.lateral_max, ...
    100*m.holgura_min, m.choques, 100*m.error_final, m.error_yaw_grados);
end

% ------------------------------------------------------------------------
function [pose0, wps] = ruta_prueba(ruta, cfg)
% Rutas a mano, hasta que esté el planificador
y = cfg.calle_eje_y;
switch ruta
    case 'recta',  pose0 = [2 y 0];             wps = [10 y];
    case 'coche',  pose0 = [7.5 0.5 0];         wps = [14 0.5];
    case 'zigzag', pose0 = [2 0.4 0];           wps = [5 0.4; 5 -1.6; 9 -1.6; 9 0.4; 13 0.4];
    case 'porton', pose0 = cfg.robot.pose_inicial;  wps = [1.6 y; 4 y];
    case 'vuelta', pose0 = [4 0.3 pi];          wps = [1.6 y; cfg.recogida];
    otherwise
        i = find(strcmp({cfg.casas.nombre}, ruta), 1);
        if isempty(i), error('Ruta desconocida: %s', ruta); end
        e = cfg.casas(i).entrega;
        pose0 = cfg.robot.pose_inicial;         wps = [1.6 y; e(1) y; e];
end
end

function m = metricas_ruta(d, est)
P = [d.pose0(1:2); d.wps];
e = inf(numel(d.t), 1);                        % distancia a la ruta ideal
for j = 1:size(P, 1) - 1
    s = P(j+1, :) - P(j, :);
    q = d.real(:, 1:2) - P(j, :);
    f = min(1, max(0, q * s' / (s * s')));
    e = min(e, vecnorm(q - f * s, 2, 2));
end
m.llega         = strcmp(est.estado, 'FIN');
m.tiempo        = d.t(end);
m.longitud      = sum(vecnorm(diff(d.real(:, 1:2)), 2, 2));
m.longitud_ideal = sum(vecnorm(diff(P), 2, 2));
m.lateral_medio = mean(e);
m.lateral_max   = max(e);
m.holgura_min   = min(d.holgura);
m.choques       = nnz(d.choque);
m.error_final   = norm(d.real(end, 1:2) - d.wps(end, :));
ey = d.real(end, 3) - est.yaw_fin;
m.error_yaw_grados = abs(rad2deg(atan2(sin(ey), cos(ey))));   % NaN si no aplica
end

function fig = figura_ruta(d, cfg, nombre, o)
fig = findobj(groot, 'Type', 'figure', 'Tag', 'probar_seguidor');
if isempty(fig)
    fig = figure('Name', 'Seguidor de waypoints', 'Tag', 'probar_seguidor', 'Position', [80 80 1000 800]);
end
clf(fig);
% dibujar solo lo que hay en esta prueba
if ~o.sorpresa, cfg.obstaculos_sorpresa = cfg.obstaculos_sorpresa([]); end
cfg.peatones = cfg.peatones(o.peatones);
ax = subplot(3, 1, [1 2], 'Parent', fig);
dibujar_urbanizacion(cfg, ax);
P = [d.pose0(1:2); d.wps];
h1 = plot(ax, P(:, 1), P(:, 2), 'b--o', 'LineWidth', 1, 'MarkerSize', 5);
h2 = plot(ax, d.real(:, 1), d.real(:, 2), 'k-', 'LineWidth', 1.8);
h = [h1 h2];  nom = {'waypoints', 'robot'};
q = strcmp(d.estado, 'ESPERAR');
if any(q)
    h(end+1) = plot(ax, d.real(q, 1), d.real(q, 2), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
    nom{end+1} = 'esperando';
end
q = strcmp(d.estado, 'BORDEAR');
if any(q)
    h(end+1) = plot(ax, d.real(q, 1), d.real(q, 2), 'g.', 'MarkerSize', 9);
    nom{end+1} = 'bordeando';
end
q = strcmp(d.estado, 'RETROCEDER');
if any(q)
    h(end+1) = plot(ax, d.real(q, 1), d.real(q, 2), 'm.', 'MarkerSize', 9);
    nom{end+1} = 'retrocediendo';
end
legend(ax, h, nom, 'Location', 'southeast');
title(ax, nombre, 'Interpreter', 'none');
ax = subplot(3, 1, 3, 'Parent', fig);
plot(ax, d.t, d.u(:, 1), d.t, d.u(:, 2), d.t, d.holgura, 'LineWidth', 1.2); grid(ax, 'on');
legend(ax, {'v (m/s)', 'w (rad/s)', 'holgura (m)'}, 'Location', 'northeastoutside');
xlabel(ax, 't (s)');
drawnow;
end