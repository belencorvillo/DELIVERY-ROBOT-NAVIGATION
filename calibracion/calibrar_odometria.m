function calibrar_odometria()
%CALIBRAR_ODOMETRIA Ruido de la odometría: Q = diag([kd*|d|, kb*|beta|]).
%   Hace N rectas y N giros en el sitio, compara la odometría con la pose real
%   y guarda kd y kb en calibracion/parametros.mat (struct 'odom').
%   Requisitos: Apolo con urbanizacion.xml en Run y startup_proyecto ejecutado.

% --- Parámetros del experimento ---
% v y w: poned las velocidades habituales del robot (kd y kb dependen de ellas)
N    = 30;              % repeticiones de cada maniobra
L    = 2;     v = 0.3;  % recta: longitud [m] y velocidad [m/s]
A    = 2*pi;  w = 0.5;  % giro: ángulo [rad] y velocidad [rad/s]
pose = [2 -0.6 0];      % en la calle, con espacio libre

% --- Experimentos ---
[eD, sD] = repetir(N, pose, v, 0, L, 'recta');
[eB, sB] = repetir(N, pose, 0, w, A, 'giro');
% e: error acumulado (odometría - real), una columna por repetición
% s: recorrido real acumulado (m o rad)

if all(eD(:) == 0) && all(eB(:) == 0)
    error('La odometría no tiene ruido: revisad las matrículas y recargad el XML en Apolo.');
end

% --- Resultados ---
odom = struct();
fprintf('\n--- AVANCE ---\n');
[odom.kd, odom.sesgo_d] = analizar(eD, sD, 'm');
fprintf('\n--- GIRO ---\n');
[odom.kb, odom.sesgo_b] = analizar(eB, sB, 'rad');
odom.v = v;  odom.w = w;      % velocidades a las que valen kd y kb
fprintf('\nPara el EKF:  Q = diag([%.3e*abs(d), %.3e*abs(beta)])\n', odom.kd, odom.kb);

% --- Guardar ---
carpeta = fileparts(mfilename('fullpath'));
f = fullfile(carpeta, 'parametros.mat');
if exist(f, 'file'), save(f, 'odom', '-append'); else, save(f, 'odom'); end

% --- Figuras para la memoria ---
fig = figure('Name', 'Calibracion de la odometria', 'Position', [100 100 1000 700]);
subplot(2, 2, 1); histogram(100*eD(end, :), 10); grid on
xlabel('error final (cm)'); ylabel('repeticiones'); title(sprintf('Rectas de %.0f m', L));
subplot(2, 2, 2); histogram(rad2deg(eB(end, :)), 10); grid on
xlabel('error final (º)'); ylabel('repeticiones'); title('Giros de 360º');
subplot(2, 2, 3); evolucion(sD, eD, odom.kd, 100);
xlabel('distancia recorrida (m)'); ylabel('error (cm)');
subplot(2, 2, 4); evolucion(sB, eB, odom.kb, 180/pi);
xlabel('ángulo girado (rad)'); ylabel('error (º)');
exportgraphics(fig, fullfile(carpeta, 'calibracion_odometria.png'), 'Resolution', 200);
fprintf('Guardados parametros.mat y calibracion_odometria.png en %s\n', carpeta);
end

% ------------------------------------------------------------------------
function [e, s] = repetir(N, pose, v, w, total, nombre)
% Repite N veces la maniobra y devuelve error y recorrido acumulados.
cfg = config_urbanizacion();
n = round(total / (max(abs(v), abs(w)) * cfg.sim.dt));   % pasos por repetición
e = zeros(n + 1, N);
s = zeros(n + 1, N);
for k = 1:N
    sim = sim_iniciar('peatones', [], 'sorpresa', false, 'pose', pose, 'refrescar', false);
    z0 = sensores_leer(sim);
    for i = 1:n
        [sim, ok] = sim_paso(sim, v, w);
        if ~ok, error('Choque en la %s %d: hace falta más espacio libre.', nombre, k); end
        z = sensores_leer(sim);
        if v ~= 0      % avance: distancia recorrida en este paso
            real = norm(z.real(1:2) - z0.real(1:2));
            odo  = norm(z.odometria(1:2) - z0.odometria(1:2));
        else           % giro: ángulo girado en este paso, en [-pi, pi]
            real = angulo(z.real(3) - z0.real(3));
            odo  = angulo(z.odometria(3) - z0.odometria(3));
        end
        e(i + 1, k) = e(i, k) + (odo - real);
        s(i + 1, k) = s(i, k) + abs(real);
        z0 = z;
    end
    fprintf('%s %d/%d: error %+.4f\n', nombre, k, N, e(end, k));
end
end

function [kvar, sesgo] = analizar(e, s, u)
% kvar: varianza del error por unidad recorrida (kd o kb)
de = diff(e);  ds = diff(s);
kvar  = var(de(:)) / mean(ds(:));      % con todos los pasos (más preciso)
final = e(end, :);
total = mean(s(end, :));
kvar_final = var(final) / total;       % solo con los errores finales (comprobación)
sesgo = mean(final) / total;
fprintf('error final: media %+.5f %s, desviación %.5f %s\n', mean(final), u, std(final), u);
fprintf('sesgo relativo: %+.3f %%  (margen por azar: +-%.3f %%)\n', ...
    100*sesgo, 100*2*std(final)/sqrt(numel(final))/total);
fprintf('varianza por %s recorrido: %.3e  (con errores finales: %.3e)\n', u, kvar, kvar_final);
end

function evolucion(s, e, kvar, escala)
% Error acumulado de cada repetición y banda teórica de +-2 sigma
plot(s, escala*e, 'Color', [0.7 0.7 0.7]); hold on; grid on
x = mean(s, 2);
banda = 2 * escala * sqrt(kvar * x);   % la varianza crece con el recorrido
h = plot(x, banda, 'r--', x, -banda, 'r--', 'LineWidth', 1.5);
legend(h(1), '\pm2\sigma del modelo', 'Location', 'northwest');
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end