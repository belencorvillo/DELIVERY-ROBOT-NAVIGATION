function M = mapa_ocupacion(cfg, resolucion, margen)
%MAPA_OCUPACION Rejilla de ocupación de la urbanización para el planificador.
%   M = mapa_ocupacion()                    -> 0.05 m/celda, inflado con el radio del robot
%   M = mapa_ocupacion(cfg, 0.1, 0.1)       -> resolución y margen extra [m]
%
%   SOLO incluye lo estático y conocido (vallas, casas, paquetería, tablón).
%   El contenedor, el coche y los peatones NO están: los tiene que resolver
%   el control reactivo.
%
%   M.ocupado   logical (filas = y, columnas = x), true = obstáculo
%   M.cspace    logical, ocupado inflado con (semiancho robot + margen) = espacio C
%   M.res       tamaño de celda [m]
%   M.xlim, M.ylim  límites del mundo
%   Conversión: [f, c] = mapa_mundo2celda(M, x, y);  [x, y] = mapa_celda2mundo(M, f, c)

if nargin < 1 || isempty(cfg), cfg = config_urbanizacion(); end
if nargin < 2 || isempty(resolucion), resolucion = 0.05; end
if nargin < 3 || isempty(margen), margen = 0.05; end

M.res = resolucion;
M.xlim = cfg.limites(1:2);
M.ylim = cfg.limites(3:4);
nx = ceil(diff(M.xlim) / M.res);
ny = ceil(diff(M.ylim) / M.res);
M.ocupado = false(ny, nx);

% Centros de celda
xc = M.xlim(1) + ((1:nx) - 0.5) * M.res;
yc = M.ylim(1) + ((1:ny) - 0.5) * M.res;
[X, Y] = meshgrid(xc, yc);

O = obstaculos_estaticos(cfg, false);
for k = 1:numel(O)
    r = O(k).rect;
    M.ocupado = M.ocupado | (X >= r(1) & X <= r(2) & Y >= r(3) & Y <= r(4));
end

M.radio_inflado = cfg.robot.semiancho + margen;   % ver nota en config_urbanizacion
M.cspace = mapa_inflar(M.ocupado, M.radio_inflado / M.res);
M.x = xc;  M.y = yc;
end
