function [v, w, est] = seguir_waypoints(pose, wps, est)
%SEGUIR_WAYPOINTS Control combinado de distancia y ángulo hacia los waypoints.
%   [v, w, est] = seguir_waypoints(pose, wps, est)
%     pose: [x y theta]     wps: Nx2 [m], el destino es la última fila
%     est : lo crea control_paso; aquí se usan y actualizan
%           .k (waypoint actual), .origen (donde empezó la ruta),
%           .yaw_fin (orientación de llegada o NaN), .estado, .p (parámetros)
%
%   w = kw * error de ángulo
%   v = vref * (1 - |error de ángulo| / ang_max), y 0 si el error es mayor
p = est.p;
N = size(wps, 1);
pos = pose(1:2);

% Pasar al siguiente waypoint si se ha alcanzado o se ha rebasado
while est.k < N && superado(pos, wps, est)
    est.k = est.k + 1;
end

d  = wps(est.k, :) - pos;
r  = norm(d);
ea = angulo(atan2(d(2), d(1)) - pose(3));

% Llegada: ya en el destino, solo queda orientarse
if strcmp(est.estado, 'LLEGADA') || (est.k == N && r < p.r_fin)
    est.estado = 'LLEGADA';
    v = 0;  w = 0;
    ef = angulo(est.yaw_fin - pose(3));
    if isnan(ef) || abs(ef) < p.ang_fin
        est.estado = 'FIN';
    else
        w = limitar(p.kw * ef, p.wmax);
    end
    return
end

vref = p.vmax;
if est.k == N, vref = min(p.vmax, max(p.kv * r, p.vmin)); end
v = vref * max(0, 1 - abs(ea) / p.ang_max);
w = limitar(p.kw * ea, p.wmax);
end

% ------------------------------------------------------------------------
function si = superado(pos, wps, est)
% Alcanzado: a menos de r_paso. Rebasado: ya se ha cruzado la perpendicular al
% tramo por el waypoint (pasa al bordear un obstáculo que lo tapa).
wp = wps(est.k, :);
if est.k == 1, ant = est.origen; else, ant = wps(est.k - 1, :); end
tramo = wp - ant;
L = norm(tramo);
e = pos - wp;
si = norm(e) < est.p.r_paso;
if ~si && L > 0
    avance = dot(e, tramo) / L;
    lado   = abs(e(1)*tramo(2) - e(2)*tramo(1)) / L;
    si = avance > 0 && lado < est.p.r_salto;
end
si = si || L == 0;
end

function x = limitar(x, m)
x = max(-m, min(m, x));
end

function a = angulo(a)
a = atan2(sin(a), cos(a));
end