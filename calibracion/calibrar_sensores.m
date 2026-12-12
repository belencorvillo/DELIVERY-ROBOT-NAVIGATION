function calibrar_sensores()
%CALIBRAR_SENSORES Ruido de los sensores (matriz R del EKF).
%   1) Láser en modo balizas: robot quieto frente a LM8 a varias distancias.
%   2) Nube láser y ultrasonido frontal: robot quieto frente a la casa_0.
%   Guarda el resultado en calibracion/parametros.mat (struct 'sens').
%   Requisitos: Apolo con urbanizacion.xml en Run y startup_proyecto ejecutado.

% --- Parámetros del experimento ---
M       = 200;                      % lecturas en cada distancia
D_LM    = [2 4 6 8 10];             % distancia del robot a la baliza [m]
D_PARED = [0.6 1 1.5 2 2.5 3];      % distancia del robot a la fachada [m]
ID      = 8;                        % baliza usada
RES_LASER = deg2rad(0.5);           % resolución angular del LMS100 [rad]

cfg = config_urbanizacion();
lm  = cfg.balizas(cfg.balizas(:, 1) == ID, 2:3);      % [x y] de la baliza
casa = cfg.casas(1);                                  % casa_0, fachada al sur
y_pared = casa.puerta(2);

% --- 1) Balizas: error = medida - verdad ---
eR = nan(M, numel(D_LM));   eA = eR;   rLM = zeros(1, numel(D_LM));
for j = 1:numel(D_LM)
    sim = colocar([lm(1) - D_LM(j), lm(2), 0]);
    for i = 1:M
        [sim, z] = leer(sim);
        k = find(z.balizas.id == ID, 1);
        if isempty(k), continue; end                  % no la ha visto
        pl = pos_laser(z.real, cfg);
        dz = cfg.robot.laser_pos(3) - cfg.balizas_altura;                        % altura
        r  = norm([lm(1) - pl(1), lm(2) - pl(2), dz]);                           % distancia 3D
        a  = angulo(atan2(lm(2) - pl(2), lm(1) - pl(1)) - z.real(3));   % ángulo
        eR(i, j) = z.balizas.distance(k) - r;
        eA(i, j) = angulo(z.balizas.angle(k) - a);
        rLM(j) = r;
    end
    if all(isnan(eR(:, j))), error('A %.1f m no se ve la baliza LM%d.', D_LM(j), ID); end
    fprintf('baliza a %.1f m: %d lecturas\n', D_LM(j), nnz(~isnan(eR(:, j))));
end

% --- 2) Nube láser (haz central) y ultrasonido frontal ---
eL = nan(M, numel(D_PARED));  eU = eL;  rL = zeros(1, numel(D_PARED));  rU = rL;
for j = 1:numel(D_PARED)
    sim = colocar([casa.puerta(1), y_pared - D_PARED(j), pi/2]);
    for i = 1:M
        [sim, z] = leer(sim);
        pl = pos_laser(z.real, cfg);
        rL(j) = y_pared - pl(2);
        rU(j) = y_pared - z.real(2) - cfg.robot.us_radio_montaje;
        eL(i, j) = z.laser((numel(z.laser) + 1) / 2) - rL(j);
        eU(i, j) = z.ultrasonidos(1) - rU(j);         % us_f es el primero
    end
    fprintf('fachada a %.1f m\n', D_PARED(j));
end

% --- Resultados: media y desviación en cada distancia ---
[mR, sR] = resumen('Balizas, distancia (m)', rLM, eR);
[mA, sA] = resumen('Balizas, ángulo (rad)',  rLM, eA);
[mL, sL] = resumen('Nube láser (m)',         rL,  eL);
[mU, sU] = resumen('Ultrasonido (m)',        rU,  eU);

% --- R de una baliza: R = diag([var_distancia, var_angulo]) ---
sens.sr_medida = sqrt(mean(sR.^2));
sens.sa_medida = sqrt(mean(sA.^2));
sens.s_laser   = sqrt(mean(sL.^2));
sens.s_us      = sqrt(mean(sU.^2));
% Si Apolo no mete ruido en las balizas, R = 0 dejaría el EKF mal condicionado.
% Mínimos: en distancia, el ruido de un haz; en ángulo, la resolución del láser
% (error uniforme dentro de un paso: paso/sqrt(12)).
sens.sr = max(sens.sr_medida, sens.s_laser);
sens.sa = max(sens.sa_medida, RES_LASER / sqrt(12));
sens.R  = diag([sens.sr^2, sens.sa^2]);
fprintf('\nMedido en balizas: sigma_r = %.2e m, sigma_a = %.2e rad\n', ...
    sens.sr_medida, sens.sa_medida);
fprintf('Usado en el EKF:   sigma_r = %.2e m, sigma_a = %.2e rad\n', sens.sr, sens.sa);
fprintf('R = diag([%.3e, %.3e])\n', sens.R(1, 1), sens.R(2, 2));

% --- Guardar (sin borrar 'odom', que viene del paso 1) ---
carpeta = fileparts(mfilename('fullpath'));
f = fullfile(carpeta, 'parametros.mat');
if exist(f, 'file'), save(f, 'sens', '-append'); else, save(f, 'sens'); end

% --- Figura para la memoria: error medio con barras de +-sigma ---
fig = figure('Name', 'Calibracion de los sensores', 'Position', [100 100 1000 700]);
barras(1, rLM, 1000*mR, 1000*sR, 'error (mm)', 'Balizas: distancia');
barras(2, rLM, rad2deg(mA), rad2deg(sA), 'error (º)', 'Balizas: ángulo');
barras(3, rL, 1000*mL, 1000*sL, 'error (mm)', 'Nube láser (haz central)');
barras(4, rU, 1000*mU, 1000*sU, 'error (mm)', 'Ultrasonido frontal');
exportgraphics(fig, fullfile(carpeta, 'calibracion_sensores.png'), 'Resolution', 200);
fprintf('Guardados parametros.mat y calibracion_sensores.png en %s\n', carpeta);
end

% ------------------------------------------------------------------------
function sim = colocar(pose)
sim = sim_iniciar('peatones', [], 'sorpresa', false, 'pose', pose, 'refrescar', false);
end

function [sim, z] = leer(sim)
% Un paso con el robot quieto, para que el sensor dé una lectura nueva
[sim, ok] = sim_paso(sim, 0, 0);
if ~ok, error('El robot está chocando en esta pose.'); end
z = sensores_leer(sim);
end

function p = pos_laser(pose, cfg)
% Posición [x y] del láser en el mundo (está desplazado del centro del robot)
c = cos(pose(3));  s = sin(pose(3));
p = pose(1:2) + [c*cfg.robot.laser_pos(1) - s*cfg.robot.laser_pos(2), ...
                 s*cfg.robot.laser_pos(1) + c*cfg.robot.laser_pos(2)];
end

function [m, s] = resumen(nombre, r, e)
m = mean(e, 1, 'omitnan');
s = std(e, 0, 1, 'omitnan');
fprintf('\n--- %s ---\n', nombre);
fprintf('  distancia %5.2f m: media %+.2e, sigma %.2e\n', [r; m; s]);
if max(s) < 1e-6
    fprintf('  Sin ruido apreciable.\n');
elseif max(s) > 1.4 * min(s)
    fprintf('  OJO: sigma cambia con la distancia; R debería depender de ella.\n');
else
    fprintf('  Sigma casi constante: R no depende de la distancia.\n');
end
end

function barras(n, r, m, s, yl, t)
subplot(2, 2, n);
errorbar(r, m, s, 'o-', 'LineWidth', 1.2, 'MarkerFaceColor', 'auto'); hold on
yline(0, 'k--'); grid on
xlabel('distancia real (m)'); ylabel(yl); title([t ' (media \pm\sigma)']);
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end