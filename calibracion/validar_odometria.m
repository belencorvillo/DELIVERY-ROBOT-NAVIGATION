function R = validar_odometria(n)
%VALIDAR_ODOMETRIA ¿Vale la Q de calibrar_odometria en los recorridos reales?
%   validar_odometria()    3 repartos completos con el control (pose real)
%   validar_odometria(n)   n repartos, cada uno con las casas en otro orden
%   No usa los datos de la calibración. Comprueba dos cosas:
%     - paso a paso: el error dividido entre su sigma debe tener varianza 1 y
%       quedar entre -2 y 2 el 95 % de las veces, a cualquier velocidad;
%     - acumulado: se propaga P con las jacobianas del EKF, sin balizas, en
%       ventanas de 10 s. El error normalizado e'*inv(P)*e, entre sus grados de
%       libertad, debe valer 1 de media.
%   La compara con la Q lineal anterior, diag([kd*|d|, kb*|beta|]).
%   Guarda calibracion/validacion_odometria.mat (struct 'R').
%   Requisitos: Apolo con urbanizacion.xml en Run y startup_proyecto ejecutado.
if nargin < 1, n = 3; end
q = load(fullfile(fileparts(mfilename('fullpath')), 'parametros.mat')).odom;
KD = 7.526e-5;  KB = 1.140e-5;            % Q lineal, calibrada a 0.3 m/s y 0.5 rad/s
modelos = {'cuadratica', @(d, b) [(q.cd*d).^2, (q.cb*b).^2]
           'lineal',     @(d, b) [KD*abs(d), KB*abs(b)]};
VENTANA = 100;                            % pasos

rng(1);
L = cell(1, n);
for k = 1:n
    L{k} = repartir(randperm(6) - 1);
    fprintf('reparto %d/%d: %d pasos\n', k, n, size(L{k}, 1));
end

R = struct('recorridos', {L}, 'odom', q);
R.pasos = cell2mat(cellfun(@incrementos, L(:), 'UniformOutput', false));  % d ed b eb
for m = 1:size(modelos, 1)
    s2 = modelos{m, 2}(R.pasos(:, 1), R.pasos(:, 3));
    r = R.pasos(:, [2 4]) ./ sqrt(s2);
    mueve = abs(R.pasos(:, [1 3])) > 1e-4;       % parado no hay ruido que medir
    e = struct();
    for j = 1:2
        x = r(mueve(:, j), j);
        e.varianza(j) = mean(x.^2);
        e.dentro(j)   = mean(abs(x) < 2);
        e.acumulada(j) = sum(s2(:, j)) / sum(R.pasos(:, 2*j).^2);  % predicha/real
    end
    [a, g] = cellfun(@(l) ventanas(l, modelos{m, 2}, VENTANA), L(:), 'UniformOutput', false);
    e.nees = cell2mat(a);  e.gl = cell2mat(g);
    limite = [3.84 5.99 7.81];                   % chi cuadrado al 95 %
    e.nees_medio  = sum(e.nees) / sum(e.gl);
    e.nees_dentro = mean(e.nees < limite(e.gl)');
    R.(modelos{m, 1}) = e;
    fprintf(['\nQ %s\n  varianza normalizada: avance %.2f, giro %.2f (ideal 1)\n' ...
        '  dentro de 2 sigma:    avance %.1f %%, giro %.1f %% (ideal 95.4)\n' ...
        '  varianza total predicha/real: avance %.2f, giro %.2f (ideal 1)\n' ...
        '  error acumulado en 10 s, normalizado: %.2f (ideal 1), %.1f %% dentro (ideal 95), %d ventanas\n'], ...
        modelos{m, 1}, e.varianza, 100*e.dentro, e.acumulada, e.nees_medio, ...
        100*e.nees_dentro, numel(e.nees));
end
save(fullfile(fileparts(mfilename('fullpath')), 'validacion_odometria.mat'), 'R');
end

% ------------------------------------------------------------------------
function L = repartir(orden)
% Reparto con obstáculos y peatones. Una fila por paso: real (3) y odometría (3)
cfg = config_urbanizacion();
y = cfg.calle_eje_y;
sim = sim_iniciar('peatones', 1:numel(cfg.peatones), 'sorpresa', true, 'refrescar', false);
L = [];
for c = orden
    e = cfg.casas(c + 1).entrega;
    rutas = {[1.6 y; e(1) y; e], [e(1) y; 1.6 y; cfg.recogida]};
    for tramo = 1:2
        est = [];
        for k = 1:ceil(180 / cfg.sim.dt)
            z = sensores_leer(sim);
            [v, w, est] = control_paso(z.real, rutas{tramo}, z, est, cfg);
            L(end+1, :) = [z.real z.odometria]; %#ok<AGROW>
            if strcmp(est.estado, 'FIN'), break; end
            sim = sim_paso(sim, v, w);
        end
    end
end
end

function P = incrementos(L)
% Avance y giro reales de cada paso, y su error: [d ed beta ebeta]
[d, b]   = mover(L(:, 1:3));
[do, bo] = mover(L(:, 4:6));
P = [d, do - d, b, bo - b];
end

function [d, b] = mover(X)
% Avance (negativo marcha atrás) y giro entre poses consecutivas. De la
% odometría solo se usan la longitud y el giro de cada paso: Apolo desplaza su
% x-y en la dirección REAL del robot, así que esa dirección no lleva ruido y
% usarla sería hacer trampa.
dx = diff(X(:, 1:2));
b  = angulo(diff(X(:, 3)));
t  = X(2:end, 3);
d  = hypot(dx(:, 1), dx(:, 2)) .* sign(sum(dx .* [cos(t) sin(t)], 2));
end

function [nees, gl] = ventanas(L, Q, n)
% Se integran d y beta de la odometría como hace la predicción del EKF (Apolo
% primero gira y luego avanza) y el error final se normaliza con su P.
% gl: grados de libertad (menos de 3 si en la ventana casi no gira)
nees = [];  gl = [];
[D, B]   = mover(L(:, 4:6));
[Dr, Br] = mover(L(:, 1:3));
for i = 1:n:size(D, 1) - n + 1
    k = i:i+n-1;
    if sum(abs(Dr(k))) < 0.5, continue; end       % casi parado
    [x, P] = integrar(D(k), B(k), Q(D(k), B(k)));
    xr = integrar(Dr(k), Br(k), zeros(n, 2));
    e = [x(1:2) - xr(1:2); angulo(x(3) - xr(3))];
    [U, s] = eig((P + P')/2, 'vector');
    ok = s > 1e-10;
    nees(end+1, 1) = sum((U(:, ok)'*e).^2 ./ s(ok)); %#ok<AGROW>
    gl(end+1, 1)   = nnz(ok); %#ok<AGROW>
end
end

function [x, P] = integrar(d, b, s2)
x = zeros(3, 1);  P = zeros(3);
for k = 1:numel(d)
    t = x(3) + b(k);
    F = [1 0 -d(k)*sin(t); 0 1 d(k)*cos(t); 0 0 1];
    G = [cos(t) -d(k)*sin(t); sin(t) d(k)*cos(t); 0 1];
    P = F*P*F' + G*diag(s2(k, :))*G';
    x = [x(1) + d(k)*cos(t); x(2) + d(k)*sin(t); t];
end
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end
