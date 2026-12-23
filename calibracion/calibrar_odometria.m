function odom = calibrar_odometria()
%CALIBRAR_ODOMETRIA Ruido de la odometría: Q = diag([(cd*d)^2, (cb*beta)^2]).
%   d y beta son el avance [m] y el giro [rad] de cada paso. cd y cb son la
%   desviación típica del error en proporción al movimiento (sin unidades).
%   Mide el error de cada paso a varias velocidades, ajusta cd y cb con todas y
%   comprueba que la varianza crece con el cuadrado del movimiento.
%   Guarda cd y cb en calibracion/parametros.mat (struct 'odom') y las medidas
%   en calibracion/medidas_odometria.mat. Después: validar_odometria().
%   Requisitos: Apolo con urbanizacion.xml en Run y startup_proyecto ejecutado.

% --- Parámetros del experimento: todo el rango de velocidades del robot ---
V = 0.1:0.1:0.6;                 % rectas [m/s]
W = [0.1 0.25 0.5 0.75 1.0];     % giros en el sitio [rad/s]
N = 1000;                        % pasos por velocidad

fprintf('\n--- AVANCE ---\n');  D = medir(V, N, true);
fprintf('\n--- GIRO ---\n');    B = medir(W, N, false);
if all(D.e(:) == 0) && all(B.e(:) == 0)
    error('La odometría no tiene ruido: revisad las matrículas y recargad el XML en Apolo.');
end

% --- Ajuste ---
odom = struct();
[odom.cd, odom.sesgo_d, odom.exp_d] = ajustar(D, 'avance');
[odom.cb, odom.sesgo_b, odom.exp_b] = ajustar(B, 'giro');
odom.v = V;  odom.w = W;         % velocidades ensayadas
fprintf('\nPara el EKF:  Q = diag([(%.4f*d)^2, (%.4f*beta)^2])\n', odom.cd, odom.cb);

% --- Guardar ---
carpeta = fileparts(mfilename('fullpath'));
f = fullfile(carpeta, 'parametros.mat');
if exist(f, 'file'), save(f, 'odom', '-append'); else, save(f, 'odom'); end
save(fullfile(carpeta, 'medidas_odometria.mat'), 'D', 'B');

% --- Figura ---
fig = figure('Name', 'Calibracion de la odometria', 'Position', [100 100 1000 700]);
subplot(2, 2, 1); varianzas(D, odom.cd, 1e6);
xlabel('velocidad lineal (m/s)'); ylabel('varianza por paso (mm^2)'); title('Avance');
subplot(2, 2, 2); varianzas(B, odom.cb, 1e6);
xlabel('velocidad angular (rad/s)'); ylabel('varianza por paso (mrad^2)'); title('Giro');
subplot(2, 2, 3); histograma(D, odom.cd); xlabel('error / (c_d d)');
subplot(2, 2, 4); histograma(B, odom.cb); xlabel('error / (c_\beta \beta)');
exportgraphics(fig, fullfile(carpeta, 'calibracion_odometria.png'), 'Resolution', 200);
fprintf('Guardados parametros.mat, medidas_odometria.mat y calibracion_odometria.png en %s\n', carpeta);
end

% ------------------------------------------------------------------------
function M = medir(vel, N, recto)
% e: error de cada paso (odometría - real); s: movimiento real de cada paso.
% Una columna por velocidad.
cfg = config_urbanizacion();
M = struct('vel', vel, 'e', nan(N, numel(vel)), 's', nan(N, numel(vel)));
for j = 1:numel(vel)
    i = 0;
    while i < N
        sim = sim_iniciar('peatones', [], 'sorpresa', false, 'pose', [2 cfg.calle_eje_y 0], ...
            'refrescar', false);
        z0 = sensores_leer(sim);
        while i < N && z0.real(1) < 17           % rectas de 15 m como máximo
            [sim, ok] = sim_paso(sim, vel(j)*recto, vel(j)*~recto);
            if ~ok, error('Choque durante la medida: hace falta más espacio libre.'); end
            z = sensores_leer(sim);
            i = i + 1;
            if recto
                M.s(i, j) = norm(z.real(1:2) - z0.real(1:2));
                M.e(i, j) = norm(z.odometria(1:2) - z0.odometria(1:2)) - M.s(i, j);
            else
                M.s(i, j) = angulo(z.real(3) - z0.real(3));
                M.e(i, j) = angulo(z.odometria(3) - z0.odometria(3)) - M.s(i, j);
            end
            z0 = z;
        end
    end
    r = corrcoef(M.e(1:end-1, j), M.e(2:end, j));     % ¿pasos independientes?
    x = M.e(:, j) - mean(M.e(:, j));                  % curtosis: 3 si es gaussiano
    fprintf('vel %.2f: desviación %.3e (%.2f %% del paso), correlación %+.3f, curtosis %.2f\n', ...
        vel(j), std(x), 100*std(x)/mean(M.s(:, j)), r(1, 2), mean(x.^4)/mean(x.^2)^2);
end
end

function [c, sesgo, expo] = ajustar(M, nombre)
% Si sigma = c*|s|, el error dividido entre s tiene la misma desviación c a
% cualquier velocidad: se juntan todos los pasos.
r = M.e(:) ./ M.s(:);
c = std(r);
sesgo = mean(r);
p = polyfit(log(mean(M.s)), log(var(M.e)), 1);        % varianza ~ s^expo
expo = p(1);
fprintf('\n%s: c = %.4f, varianza ~ paso^%.2f\n', nombre, c, expo);
fprintf('sesgo relativo: %+.3f %%  (margen por azar: +-%.3f %%)\n', ...
    100*sesgo, 100*2*c/sqrt(numel(r)));
end

function varianzas(M, c, escala)
dt = config_urbanizacion().sim.dt;
x = linspace(0, max(M.vel), 100);
plot(x, escala*(c*x*dt).^2, 'r-', 'LineWidth', 1.5); hold on; grid on
plot(M.vel, escala*var(M.e), 'bo', 'MarkerFaceColor', 'b');
legend('modelo', 'medida', 'Location', 'northwest');
end

function histograma(M, c)
histogram(M.e ./ (c*M.s), 40, 'Normalization', 'pdf', 'EdgeColor', 'none'); hold on; grid on
x = linspace(-4, 4, 200);
plot(x, exp(-x.^2/2)/sqrt(2*pi), 'r-', 'LineWidth', 1.5);
ylabel('densidad'); legend('todas las velocidades', 'N(0,1)');
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end
