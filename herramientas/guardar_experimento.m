function base = guardar_experimento(modulo, nombre, datos, metricas, p, fig)
%GUARDAR_EXPERIMENTO Guarda una prueba para poder usarla en la memoria.
%   base = guardar_experimento('control', 'porton', datos, metricas, p, fig)
%     datos   : struct con las señales a lo largo del tiempo
%     metricas: struct de números sueltos (una columna del resumen cada uno)
%     p       : struct con los parámetros usados
%     fig     : figura (opcional)
%
%   Crea en resultados/<modulo>/ (se sube a git):
%     <nombre>_AAAAMMDD_HHMMSS.mat   datos, metricas y p
%     <nombre>_AAAAMMDD_HHMMSS.png   la figura
%     resumen.csv                    una fila por prueba
%   Para verlo:  T = readtable('resultados/control/resumen.csv')
raiz = fileparts(fileparts(mfilename('fullpath')));
carpeta = fullfile(raiz, 'resultados', modulo);
if ~exist(carpeta, 'dir'), mkdir(carpeta); end

fecha = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
id = [nombre '_' fecha];
base = fullfile(carpeta, id);
save([base '.mat'], 'datos', 'metricas', 'p');
if nargin > 5 && ~isempty(fig) && ishandle(fig)
    exportgraphics(fig, [base '.png'], 'Resolution', 200);
end

fila = struct2table(metricas);
fila = addvars(fila, string(nombre), string(fecha), 'Before', 1, 'NewVariableNames', {'prueba', 'fecha'});
fila.parametros = string(jsonencode(p));
csv = fullfile(carpeta, 'resumen.csv');
if exist(csv, 'file')
    writetable(fila, csv, 'WriteMode', 'append', 'WriteVariableNames', false);
else
    writetable(fila, csv);
end
fprintf('Guardado %s (.mat, .png y fila en resumen.csv)\n', base);
end