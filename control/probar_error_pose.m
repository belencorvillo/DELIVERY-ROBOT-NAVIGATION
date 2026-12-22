function T = probar_error_pose(varargin)
%PROBAR_ERROR_POSE ¿Cuánto error de localización aguanta el control?
%   probar_error_pose()                    barrido completo, calle despejada
%   probar_error_pose('obstaculos', true)  igual, con contenedor, coche y peatones
%   Opciones: 'pos' [m], 'ang' [grados], 'juntos' [m grados; ...] (niveles),
%             'n' (repartos por nivel), 'p',
%             'tau' [s] (inf: el error es fijo en todo el reparto, un sesgo)
%
%   Al control se le da la pose real más un error como el que deja un EKF: va
%   cambiando poco a poco (tau = 2 s) y tiene la desviación típica pedida:
%       e(k+1) = a*e(k) + sigma*sqrt(1-a^2)*N(0,1),   a = exp(-dt/tau)
%   Se barre primero el error de posición (sin error de ángulo), luego al revés y
%   al final los dos a la vez, que es lo que pasa con un EKF de verdad.
%   Cada reparto es ida y vuelta a una casa: cruza el portón dos veces.
%   Se guarda en resultados/error_pose/.
op = inputParser;
op.addParameter('pos', [0 0.02 0.04 0.06 0.08 0.10 0.15]);
op.addParameter('ang', [1 2 4 6 8 12]);
op.addParameter('juntos', [0.03 1; 0.05 2; 0.10 4]);
op.addParameter('n', 6);
op.addParameter('tau', 2);
op.addParameter('obstaculos', false);
op.addParameter('p', config_control());
op.parse(varargin{:});
o = op.Results;
T_MAX = 120;                                   % [s] simulados por trayecto

cfg = config_urbanizacion();
y = cfg.calle_eje_y;
a = exp(-cfg.sim.dt / o.tau);
peatones = [];
if o.obstaculos, peatones = 1:numel(cfg.peatones); end
niveles = [o.pos(:), zeros(numel(o.pos), 1); zeros(numel(o.ang), 1), o.ang(:); ...
           reshape(o.juntos, [], 2)];
T = table();
for j = 1:size(niveles, 1)
    sigma = [niveles(j, 1) niveles(j, 1) deg2rad(niveles(j, 2))];
    bien = 0;  choques = 0;  hmin = inf;  efin = [];
    for i = 1:o.n
        azar = RandStream('mt19937ar', 'Seed', i);       % mismos sorteos en cada nivel
        e = cfg.casas(mod(i - 1, numel(cfg.casas)) + 1).entrega;
        rutas = {[1.6 y; e(1) y; e], [e(1) y; 1.6 y; cfg.recogida]};
        sim = sim_iniciar('peatones', peatones, 'sorpresa', o.obstaculos);
        err = sigma .* randn(azar, 1, 3);
        for tramo = 1:2
            est = struct('p', o.p);
            ch = 0;
            for k = 1:ceil(T_MAX / cfg.sim.dt)
                z = sensores_leer(sim);
                err = a * err + sqrt(1 - a^2) * sigma .* randn(azar, 1, 3);
                pose = z.real + err;
                pose(3) = atan2(sin(pose(3)), cos(pose(3)));
                [v, w, est] = control_paso(pose, rutas{tramo}, z, est, cfg);
                hmin = min(hmin, holgura_robot(z.real, cfg, o.obstaculos, sim.peatones));
                if strcmp(est.estado, 'FIN'), break; end
                [sim, ok] = sim_paso(sim, v, w);
                ch = ch + ~ok;
            end
            llega = strcmp(est.estado, 'FIN');
            bien = bien + (llega && ch == 0);
            choques = choques + (ch > 0);
            if llega, efin(end+1) = norm(z.real(1:2) - rutas{tramo}(end, :)); end %#ok<AGROW>
        end
    end
    fila = table(niveles(j, 1), niveles(j, 2), 2*o.n, bien, choques, hmin, mean(efin), ...
        'VariableNames', {'sigma_pos', 'sigma_ang', 'trayectos', 'bien', ...
        'con_choque', 'holgura_min', 'error_final'});
    disp(fila);
    T = [T; fila]; %#ok<AGROW>
end

fig = figure('Name', 'Error de pose', 'Position', [80 80 1000 420]);
es_pos = T.sigma_ang == 0;
dibujar(subplot(1, 2, 1, 'Parent', fig), T(es_pos, :), 100*T.sigma_pos(es_pos), '\sigma de posición (cm)');
es_ang = T.sigma_pos == 0;
dibujar(subplot(1, 2, 2, 'Parent', fig), T(es_ang, :), T.sigma_ang(es_ang), '\sigma de ángulo (grados)');

nombre = 'despejado';
if o.obstaculos, nombre = 'obstaculos'; end
if isinf(o.tau), nombre = [nombre '_sesgo']; end
m = struct('trayectos', sum(T.trayectos), 'bien', sum(T.bien), 'con_choque', sum(T.con_choque));
guardar_experimento('error_pose', nombre, struct('tabla', T, 'tau', o.tau), m, o.p, fig);
end

% ------------------------------------------------------------------------
function dibujar(ax, T, x, etiqueta)
yyaxis(ax, 'left');
plot(ax, x, 100 * T.bien ./ T.trayectos, '-o', 'LineWidth', 1.5);
ylabel(ax, 'trayectos sin fallo (%)');  ylim(ax, [0 105]);
yyaxis(ax, 'right');
plot(ax, x, 100 * T.holgura_min, '--s', 'LineWidth', 1.2);
ylabel(ax, 'holgura mínima (cm)');  ylim(ax, [0 16]);
xlabel(ax, etiqueta);  grid(ax, 'on');
end
