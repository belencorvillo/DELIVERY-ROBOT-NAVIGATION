function [v, w, est] = control_paso(pose, wps, z, est, cfg)
%CONTROL_PASO Un paso del control: es la función que llama el demostrador.
%   [v, w, est] = control_paso(pose, wps, z, est, cfg)
%     pose: [x y theta] estimada, theta en [-pi, pi] (EKF)
%     wps : Nx2 en metros, con el destino en la última fila (planificador)
%     z   : sensores_leer(sim)
%     est : memoria del control. Pasad [] al empezar CADA ruta nueva y luego
%           devolved siempre el que sale.
%     v, w: consigna para sim_paso
%
%   est.estado:
%     'SEGUIR'     va hacia el waypoint
%     'ESPERAR'    algo le corta el paso: no avanza (pero sí puede girar)
%     'BORDEAR'    no se ha apartado: lo rodea por el lado más libre
%     'RETROCEDER' no cabe por ningún lado: se aparta para dejar pasar
%     'LLEGADA'    en el destino, orientándose
%     'FIN'        ruta terminada
%   Si el destino es la entrega de una casa, llega mirando a la puerta.
%
%   Uso:   est = [];
%          while isempty(est) || ~strcmp(est.estado, 'FIN')
%              z = sensores_leer(sim);
%              [v, w, est] = control_paso(pose, wps, z, est, cfg);
%              sim = sim_paso(sim, v, w);
%          end
%
%   Para usar otros parámetros: est = struct('p', p) en vez de [].

if isempty(est) || ~isfield(est, 'estado')
    est = iniciar(pose, wps, est, cfg);
end
[v, w, est] = seguir_waypoints(pose, wps, est);
if any(strcmp(est.estado, {'LLEGADA', 'FIN'})), return; end

% --- Reactivo ---
p  = est.p;
us = z.ultrasonidos;
d  = wps(est.k, :) - pose(1:2);
r  = norm(d);                                        % distancia al waypoint
ea = atan2(d(2), d(1)) - pose(3);
ea = atan2(sin(ea), cos(ea));                        % ángulo hacia el waypoint
r_dest = inf;
if est.k == size(wps, 1), r_dest = r; end
[bloqueado, libre] = detectar_frontal(us, r_dest, p);
pegado = min(us) < p.d_giro;             % si gira en el sitio, le da con la esquina

switch est.estado
    case 'SEGUIR'
        if (bloqueado && v > 0) || (pegado && v == 0)
            est = esperar(est, z.t);
        end
    case 'ESPERAR'
        if ~libre || pegado
            est.t_libre = NaN;
        elseif isnan(est.t_libre)
            est.t_libre = z.t;
        elseif z.t - est.t_libre >= p.t_libre
            est.estado = 'SEGUIR';
        end
        if isnan(est.t_libre) && z.t - est.t_espera >= p.t_espera     % no se aparta
            [lado, cabe] = elegir_lado(us, ea, p);
            if est.otro_lado ~= 0, lado = est.otro_lado; end
            if cabe && ~pegado && r_dest > p.r_puerta
                est.estado   = 'BORDEAR';
                est.lado     = lado;
                est.D_ant    = NaN;
                est.t_bordeo = z.t;
            else                          % no cabe: dejarle sitio para que pase
                est.estado   = 'RETROCEDER';
                est.p_atras  = pose(1:2);
            end
        end
    case 'BORDEAR'
        if hueco_hacia(us, ea, r, p, cfg)
            est.estado = 'SEGUIR';        % ya se puede ir directo al waypoint
            est.otro_lado = 0;
        elseif z.t - est.t_bordeo > p.t_bordeo
            est = esperar(est, z.t);      % no lo consigue: probar por el otro lado
            est.otro_lado = -est.lado;
        end
    case 'RETROCEDER'
        if norm(pose(1:2) - est.p_atras) > p.d_atras || us(8) < p.d_detras
            est = esperar(est, z.t);
        end
end

switch est.estado
    case 'ESPERAR'
        v = 0;
        if pegado, w = 0; end
    case 'BORDEAR'
        [v, w, est] = bordear(us, est, cfg.sim.dt);
    case 'RETROCEDER'
        v = -p.v_atras;  w = 0;
end
end

% ------------------------------------------------------------------------
function est = esperar(est, t)
est.estado   = 'ESPERAR';
est.t_espera = t;                         % cuándo empezó a esperar
est.t_libre  = NaN;                       % desde cuándo está despejado
end

function si = hueco_hacia(us, ea, r, p, cfg)
% ¿Cabe el robot en línea recta hacia el waypoint? Cada ultrasonido ve algo a
% distancia us dentro de su cono. Estorba si está a menos de d_salida y, en el
% peor punto del cono, queda a menos de media_via de esa línea recta.
dif = abs(atan2(sin(cfg.robot.us_angulos - ea), cos(cfg.robot.us_angulos - ea)));
dif = max(0, dif - cfg.robot.us_cono);
delante = dif < pi/2;
lateral = (cfg.robot.us_radio_montaje + us) .* sin(dif);
si = all(~delante | us > min(p.d_salida, r) | lateral > p.media_via);
end

function est = iniciar(pose, wps, est, cfg)
if isempty(est), est = struct('p', config_control()); end
est.estado  = 'SEGUIR';
est.k       = 1;
est.origen  = pose(1:2);
est.yaw_fin = NaN;                      % sin orientación de llegada
est.t_espera = NaN;
est.t_libre  = NaN;
est.otro_lado = 0;                      % ~= 0: lado obligado tras un intento fallido
for c = cfg.casas
    if norm(c.entrega - wps(end, :)) < 0.1, est.yaw_fin = c.yaw_entrega; end
end
end