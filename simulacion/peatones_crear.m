function P = peatones_crear(cfg, activos)
%PEATONES_CREAR Estado inicial de los peatones definidos en cfg.peatones.
%   P = peatones_crear(cfg)            -> todos activos
%   P = peatones_crear(cfg, [1 3])     -> solo Persona1 y Persona3
%   P = peatones_crear(cfg, [])        -> ninguno (p. ej. para calibrar)
%
%   Cada peatón avanza a lo largo de su ruta (polilínea) parametrizada por la
%   distancia recorrida s. Ver peatones_paso.

n = numel(cfg.peatones);
if nargin < 2, activos = 1:n; end
P = struct('nombre', {}, 'ruta', {}, 'Lacum', {}, 'Ltot', {}, 's', {}, 'dir', {}, ...
           'velocidad', {}, 'espera', {}, 'espera_rest', {}, 'modo', {}, ...
           'pos', {}, 'yaw', {}, 'parado', {}, 'activo', {});
for i = 1:n
    d = cfg.peatones(i);
    ruta = d.ruta;
    if strcmp(d.modo, 'bucle'), ruta = [ruta; ruta(1, :)]; end
    seg = sqrt(sum(diff(ruta).^2, 2));
    p.nombre = d.nombre;
    p.ruta = ruta;
    p.Lacum = [0; cumsum(seg)];
    p.Ltot = p.Lacum(end);
    p.s = 0;
    p.dir = 1;
    p.velocidad = d.velocidad;
    p.espera = d.espera;
    p.espera_rest = 0;
    p.modo = d.modo;
    [p.pos, p.yaw] = punto_en_ruta(p, 0);
    p.parado = false;
    p.activo = ismember(i, activos);
    if ~p.activo, p.pos = cfg.lugar_aparcamiento + [0, 1.0 * i]; end
    P(i) = p; %#ok<AGROW>
end
end
