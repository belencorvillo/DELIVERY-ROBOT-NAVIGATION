function [v, w, est] = bordear(us, est, dt)
%BORDEAR Rodea un obstáculo manteniéndolo a un lado, a distancia fija.
%   [v, w, est] = bordear(us, est, dt)
%     est.lado  : +1 rodea por la izquierda (obstáculo a la derecha), -1 al revés
%     est.D_ant : distancia lateral del paso anterior (NaN al empezar)
%
%   1) Si hay algo delante: gira en el sitio hacia el lado libre.
%   2) Si ve el obstáculo al lado: lo mantiene a d_bordeo del centro del robot.
%   3) Si lo pierde (ha pasado la esquina): traza un arco para rodearla.
p = est.p;  s = est.lado;
if s > 0, o = us([3 5 7]); else, o = us([2 4 6]); end    % los del lado del obstáculo

% Distancia del centro del robot al obstáculo: la menor entre el ultrasonido
% lateral y el de 1 rad, que mira algo adelantado y anticipa las esquinas
D = min(o(3) + 0.22, 0.96*o(2) + 0.19);

if us(1) < p.d_girar || o(1) < p.d_girar_diag
    v = 0;                                               % 1) girar
    w = s * p.w_bordeo;
    D = NaN;
elseif D < p.d_perdido
    if isnan(est.D_ant), dD = 0; else, dD = (D - est.D_ant) / dt; end
    dD = max(-p.v_bordeo, min(p.v_bordeo, dD));
    v = p.v_bordeo;                                      % 2) mantener distancia
    w = -s * (p.kp_bordeo * (D - p.d_bordeo) + p.kd_bordeo * dD);
    w = max(-p.w_bordeo, min(p.w_bordeo, w));
else
    v = p.v_bordeo;                                      % 3) rodear la esquina
    w = -s * p.v_bordeo / p.d_bordeo;
    D = NaN;
end
est.D_ant = D;
end