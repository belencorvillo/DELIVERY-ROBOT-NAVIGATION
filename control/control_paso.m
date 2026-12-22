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
%     'DESATASCAR' se le manda moverse y no se mueve: deshace el último mando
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

% --- Atasco: se le manda moverse y la odometría no cambia (choca con algo
% que los ultrasonidos no ven bien). Se deshace el último movimiento.
if any(strcmp(est.estado, {'SEGUIR', 'BORDEAR'})) && ~isempty(est.u_ant) && ...
        (abs(est.u_ant(1)) > 0.05 || abs(est.u_ant(2)) > 0.1)
    dq = z.odometria - est.odo_ant;
    if norm(dq(1:2)) < 0.002 && abs(atan2(sin(dq(3)), cos(dq(3)))) < 0.005
        est.n_quieto = est.n_quieto + 1;
    else
        est.n_quieto = 0;
    end
    if est.n_quieto * cfg.sim.dt >= p.t_atasco
        est.estado  = 'DESATASCAR';
        est.u_atras = -est.u_ant;
        est.t_atasco = z.t;
        est.n_quieto = 0;
    end
end

switch est.estado
    case 'DESATASCAR'
        if z.t - est.t_atasco >= p.t_desatascar
            est = esperar(est, z.t);
        end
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
            if r_dest < p.r_acepta        % es la puerta: la pose se queda corta
                est.estado = 'LLEGADA';
                v = 0;  w = 0;
                return
            end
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
    case 'SEGUIR'
        if v > 0                          % centrarse entre lo que haya a los lados,
            % salvo al frenar para llegar al destino, donde impediría el giro final
            w = w + p.k_centrar * min(1, v / p.v_centrar) * (min(us(2), p.d_centrar) - min(us(3), p.d_centrar) ...
                                 + min(us(4), p.d_centrar) - min(us(5), p.d_centrar));
            w = max(-p.wmax, min(p.wmax, w));
        end
        % no girar hacia un lado que tiene algo pegado: lo barrería la esquina
        if min(us([5 7])) < p.d_lado, w = max(w, 0); end      % derecha
        if min(us([4 6])) < p.d_lado, w = min(w, 0); end      % izquierda
    case 'DESATASCAR'
        v = est.u_atras(1);  w = est.u_atras(2);
    case 'ESPERAR'
        v = 0;
        if pegado, w = 0; end
    case 'BORDEAR'
        [v, w, est] = bordear(us, est, cfg.sim.dt);
    case 'RETROCEDER'
        v = -p.v_atras;  w = 0;
end
est.u_ant   = [v w];
est.odo_ant = z.odometria;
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
est.u_ant    = [];                      % último mando, para detectar atascos
est.odo_ant  = [];
est.n_quieto = 0;
for c = cfg.casas
    if norm(c.entrega - wps(end, :)) < 0.1, est.yaw_fin = c.yaw_entrega; end
end
end