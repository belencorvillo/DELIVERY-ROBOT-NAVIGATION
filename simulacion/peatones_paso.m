function P = peatones_paso(P, dt, pos_robot, cfg)
%PEATONES_PASO Avanza dt segundos a todos los peatones activos.
%   P = peatones_paso(P, dt, pos_robot, cfg)
%     pos_robot: [x y] REAL del robot (apoloGetLocationMRobot) o [] para ignorarlo.
%
%   Comportamiento:
%     - 'idavuelta': va del primer al último punto, espera 'espera' s y vuelve.
%     - 'bucle'    : recorre el polígono cerrado; espera 'espera' s al cerrar
%                    cada vuelta.
%     - Cortesía: si su siguiente posición queda a menos de
%       cfg.peaton.distancia_cortesia del robot, se queda quieto ese paso.
%       (Es "el mundo" el que usa la posición real, no el robot: el robot solo
%       se entera de los peatones por sus sensores.)

if nargin < 3, pos_robot = []; end
dcort = cfg.peaton.distancia_cortesia;

for i = 1:numel(P)
    p = P(i);
    if ~p.activo, continue; end
    if p.espera_rest > 0
        p.espera_rest = max(0, p.espera_rest - dt);
        P(i) = p;
        continue;
    end

    s_nuevo = p.s + p.dir * p.velocidad * dt;
    llega = false;
    switch p.modo
        case 'idavuelta'
            if s_nuevo >= p.Ltot, s_nuevo = p.Ltot; llega = true;
            elseif s_nuevo <= 0,  s_nuevo = 0;      llega = true; end
        case 'bucle'
            if s_nuevo >= p.Ltot, s_nuevo = s_nuevo - p.Ltot; llega = true; end
    end

    [pos_nueva, yaw] = punto_en_ruta(p, s_nuevo);
    if ~isempty(pos_robot) && norm(pos_nueva - pos_robot(1:2)) < dcort
        p.parado = true;            % cede el paso al robot
        P(i) = p;
        continue;
    end

    p.parado = false;
    p.s = s_nuevo;
    p.pos = pos_nueva;
    p.yaw = yaw;
    if llega
        p.espera_rest = p.espera;
        if strcmp(p.modo, 'idavuelta'), p.dir = -p.dir; end
    end
    P(i) = p;
end
end
