function E = estudiar_velocidad()
%ESTUDIAR_VELOCIDAD ¿Depende el ruido de la odometría de la velocidad?
%   Repite la medida de la odometría a varias velocidades y compara la varianza
%   por paso con la que da Q = diag([kd*|d|, kb*|beta|]) (calibrar_odometria).
%   Guarda calibracion/estudio_velocidad.mat (struct 'E').
%   Requisitos: Apolo con urbanizacion.xml en Run y startup_proyecto ejecutado.
V = 0.1:0.1:0.6;                 % [m/s]
W = [0.1 0.25 0.5 0.75 1.0];     % [rad/s]
N = 1000;                        % pasos por velocidad
E.v = medir(V, N, true);
E.w = medir(W, N, false);
save(fullfile(fileparts(mfilename('fullpath')), 'estudio_velocidad.mat'), 'E');
end

function T = medir(vel, N, recto)
cfg = config_urbanizacion();
T = table();
for u = vel
    e = nan(N, 1);  paso = nan(N, 1);  i = 0;
    while i < N
        sim = sim_iniciar('peatones', [], 'sorpresa', false, 'pose', [2 -0.6 0], 'refrescar', false);
        z0 = sensores_leer(sim);
        while i < N && z0.real(1) < 17               % recta de 15 m como máximo
            [sim, ok] = sim_paso(sim, u*recto, u*~recto);
            if ~ok, error('Choque durante la medida.'); end
            z = sensores_leer(sim);
            i = i + 1;
            if recto
                paso(i) = norm(z.real(1:2) - z0.real(1:2));
                e(i) = norm(z.odometria(1:2) - z0.odometria(1:2)) - paso(i);
            else
                paso(i) = angulo(z.real(3) - z0.real(3));
                e(i) = angulo(z.odometria(3) - z0.odometria(3)) - paso(i);
            end
            z0 = z;
        end
    end
    r = corrcoef(e(1:end-1), e(2:end));              % ¿pasos independientes?
    fila = table(u, mean(paso), mean(e), std(e), r(1, 2), kurtosis_simple(e), 'VariableNames', ...
        {'velocidad', 'paso', 'media', 'sigma', 'correlacion', 'curtosis'});
    disp(fila);
    T = [T; fila]; %#ok<AGROW>
end
T.sigma_rel = T.sigma ./ T.paso;
end

function k = kurtosis_simple(e)
e = e - mean(e);  k = mean(e.^4) / mean(e.^2)^2;     % 3 si es gaussiano
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end
