function [x, y] = mapa_celda2mundo(M, f, c)
%MAPA_CELDA2MUNDO Índices (fila, columna) de M -> centro de la celda en el mundo [m].
x = M.xlim(1) + (c - 0.5) * M.res;
y = M.ylim(1) + (f - 0.5) * M.res;
end
