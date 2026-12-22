function p = config_control()
%CONFIG_CONTROL Parámetros del control. Único sitio donde se ajustan.
%   Para probar otro valor sin tocar este fichero:
%       p = config_control();  p.kw = 4;  probar_seguidor('zigzag', 'p', p);

% --- Límites del robot ---
p.vmax = 0.6;        % [m/s]
p.wmax = 1.0;        % [rad/s]

% --- Seguimiento de waypoints ---
p.kv      = 0.8;     % v = kv * distancia (solo frena al llegar al destino)
p.kw      = 2.0;     % w = kw * error de ángulo
p.ang_max = 0.8;     % [rad] con más error de ángulo que este, gira en el sitio
p.r_paso  = 0.15;    % [m] waypoint intermedio alcanzado
p.r_salto = 1.5;     % [m] waypoint rebasado a menos de esto de lado: se da por pasado
% --- Llegada al destino ---
p.r_fin   = 0.05;    % [m]
p.ang_fin = 0.03;    % [rad]
p.vmin    = 0.05;    % [m/s] para no quedarse a las puertas del destino

% --- Control Reactivo: parar ante un obstáculo (lecturas de los ultrasonidos) ---
p.d_parar       = 0.60;  % [m] frontal: por debajo, se para
p.d_seguir      = 0.90;  % [m] frontal: por encima, sigue
p.d_diag        = 0.30;  % [m] diagonales: por debajo, se para (en el portón leen ~0.4)
p.d_diag_seguir = 0.33;  % [m] diagonales: por encima, sigue
p.t_libre       = 0.5;   % [s] tiempo despejado antes de arrancar
p.margen_dest   = 0.08;  % [m] hueco delante del robot al llegar al destino


% --- Control Reactivo: bordear lo que no se aparta ---
p.t_espera     = 3.0;    % [s] espera antes de bordear (por si es una persona)
p.v_bordeo     = 0.3;    % [m/s]
p.w_bordeo     = 0.8;    % [rad/s]
p.d_bordeo     = 0.65;   % [m] del centro del robot al obstáculo
p.d_perdido    = 1.2;    % [m] más lejos que esto, se da por perdido (esquina)
p.kp_bordeo    = 1.5;    % corrige la distancia
p.kd_bordeo    = 1.5;    % amortigua
p.d_girar      = 0.60;   % [m] frontal: por debajo, gira en el sitio
p.d_girar_diag = 0.35;   % [m] diagonal del lado del obstáculo: igual
p.d_salida     = 1.0;    % [m] hueco hacia el waypoint para dejar de bordear
p.media_via    = 0.45;   % [m] media anchura libre que pide para esa salida
p.us_lejos     = 2.0;    % [m] para elegir lado, más lejos que esto da igual
p.hueco_min    = 0.5;    % [m] si al lado hay menos, no cabe
p.t_bordeo     = 25;     % [s] si tarda más, para y prueba por el otro lado

% --- Control Reactivo: apartarse cuando no cabe ---
p.d_giro       = 0.17;   % [m] con algo más cerca no gira en el sitio
p.r_puerta     = 1.3;    % [m] a menos de esto del destino no bordea, se aparta
p.d_atras      = 0.6;    % [m] cuánto retrocede
p.v_atras      = 0.2;    % [m/s]
p.d_detras     = 0.30;   % [m] ultrasonido trasero: por debajo, deja de retroceder

% --- Control Reactivo: corregir con los sensores los fallos de la pose ---
p.k_centrar    = 2.0;    % giro hacia el lado más despejado (en el portón, lo centra)
p.d_centrar    = 0.60;   % [m] solo cuenta lo que esté más cerca que esto
p.v_centrar    = 0.30;   % [m/s] por debajo, el centrado se va apagando
p.r_acepta     = 0.20;   % [m] a esto del destino y sin poder avanzar, ha llegado
p.d_lado       = 0.17;   % [m] lateral: con algo más cerca, no gira hacia ese lado
p.t_atasco     = 0.5;    % [s] mandando moverse sin que cambie la odometría: atascado
p.t_desatascar = 1.0;    % [s] deshaciendo el último mando
end
