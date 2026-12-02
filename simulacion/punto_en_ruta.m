function [pos, yaw] = punto_en_ruta(p, s)
%PUNTO_EN_RUTA Posición y orientación del peatón p a la distancia s de su ruta.
s = min(max(s, 0), p.Ltot);
k = find(p.Lacum <= s, 1, 'last');
k = min(k, size(p.ruta, 1) - 1);
a = p.ruta(k, :);  b = p.ruta(k + 1, :);
lseg = p.Lacum(k + 1) - p.Lacum(k);
if lseg > 0, t = (s - p.Lacum(k)) / lseg; else, t = 0; end
pos = a + t * (b - a);
yaw = atan2(b(2) - a(2), b(1) - a(1));
if isfield(p, 'dir') && p.dir < 0, yaw = yaw + pi; end
end
