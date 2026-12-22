function T = probar_porton(varargin)
%PROBAR_PORTON Cruce del portón cuando la localización se equivoca de lado.
%   probar_porton()                  sesgos laterales de -15 a 15 cm
%   Opciones: 'sesgos' [m], 'k' (valores de k_centrar que se comparan)
%   El robot vuelve de la calle a la recogida con la pose real más un sesgo
%   lateral fijo. Se guarda en resultados/porton/.
op = inputParser;
op.addParameter('sesgos', -0.15:0.025:0.15);
op.addParameter('k', [0 1 2 4]);
op.parse(varargin{:});
o = op.Results;
cfg = config_urbanizacion();
y = cfg.calle_eje_y;
wps = [1.6 y; cfg.recogida];
T = table();
for k = o.k
    for s = o.sesgos
        p = config_control();  p.k_centrar = k;
        sim = sim_iniciar('peatones', [], 'sorpresa', false, 'pose', [4 y pi]);
        est = struct('p', p);  h = inf;  ch = 0;  retro = 0;
        for i = 1:600
            z = sensores_leer(sim);
            [v, w, est] = control_paso(z.real + [0 s 0], wps, z, est, cfg);
            if abs(z.real(1) - 0.85) < 0.4, h = min(h, holgura_robot(z.real, cfg, false, sim.peatones)); end
            retro = retro + strcmp(est.estado, 'RETROCEDER');
            if strcmp(est.estado, 'FIN'), break; end
            [sim, ok] = sim_paso(sim, v, w);
            ch = ch + ~ok;
        end
        T = [T; table(k, s, strcmp(est.estado, 'FIN'), z.t, h, ch, retro*cfg.sim.dt, 'VariableNames', ...
            {'k_centrar', 'sesgo', 'llega', 'tiempo', 'holgura_porton', 'choques', 'retrocediendo'})]; %#ok<AGROW>
    end
end
disp(T);
guardar_experimento('porton', 'sesgo_lateral', struct('tabla', T), struct('filas', height(T)), config_control());
end
