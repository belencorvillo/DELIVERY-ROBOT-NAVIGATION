function h = holgura_robot(pose, cfg, sorpresa, peatones)
%HOLGURA_ROBOT Distancia real [m] del borde del robot a lo más cercano.
%   h = holgura_robot(pose, cfg, sorpresa, peatones)
%     pose: [x y theta] REAL (solo para evaluar pruebas, no para controlar)
%     sorpresa: true si están puestos el contenedor y el coche
%     peatones: sim.peatones
%   El robot se aproxima por un cuadrado de lado 2*cfg.robot.semiancho.
a = cfg.robot.semiancho;
R = [cos(pose(3)) -sin(pose(3)); sin(pose(3)) cos(pose(3))];
s = linspace(-a, a, 21)';  u = a * ones(21, 1);
borde = [s u; s -u; u s; -u s] * R' + pose(1:2);
h = inf;
for o = obstaculos_estaticos(cfg, sorpresa)
    r = o.rect;
    dx = max(max(r(1) - borde(:, 1), borde(:, 1) - r(2)), 0);
    dy = max(max(r(3) - borde(:, 2), borde(:, 2) - r(4)), 0);
    h = min([h; hypot(dx, dy)]);
    % esquinas del obstáculo frente a los lados del robot
    h = min([h; dist_robot([r([1 1 2 2])' r([3 4 3 4])'], pose, R, a)]);
end
for q = peatones
    if q.activo
        h = min(h, max(0, dist_robot(q.pos(1:2), pose, R, a) - cfg.peaton.radio));
    end
end
end

function d = dist_robot(P, pose, R, a)
L = abs((P - pose(1:2)) * R);             % puntos en el marco del robot
d = hypot(max(L(:, 1) - a, 0), max(L(:, 2) - a, 0));
end