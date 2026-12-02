function [f, c] = mapa_mundo2celda(M, x, y)
%MAPA_MUNDO2CELDA Coordenadas del mundo [m] -> índices (fila, columna) de M.
c = floor((x - M.xlim(1)) / M.res) + 1;
f = floor((y - M.ylim(1)) / M.res) + 1;
c = min(max(c, 1), size(M.ocupado, 2));
f = min(max(f, 1), size(M.ocupado, 1));
end
