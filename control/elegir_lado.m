function [lado, cabe] = elegir_lado(us, ea, p)
%ELEGIR_LADO Por qué lado rodear un obstáculo: el que tenga más hueco.
%   [lado, cabe] = elegir_lado(us, ea, p)
%     us  : z.ultrasonidos, en el orden de cfg.robot.us_nombres
%     ea  : ángulo hacia el waypoint respecto al robot (para desempatar)
%     lado: +1 izquierda, -1 derecha
%     cabe: false si en ese lado no hay sitio (p. ej. en mitad del portón)
izq = us([2 4 6]);   der = us([3 5 7]);      % a 0.5, 1.0 y pi/2 rad
hueco_izq = sum(min(izq, p.us_lejos));
hueco_der = sum(min(der, p.us_lejos));
if abs(hueco_izq - hueco_der) < 0.1          % empate: hacia el waypoint
    if ea >= 0, lado = 1; else, lado = -1; end
elseif hueco_izq > hueco_der
    lado = 1;
else
    lado = -1;
end
if lado > 0, cabe = min(izq(2:3)) > p.hueco_min;
else,        cabe = min(der(2:3)) > p.hueco_min; end
end