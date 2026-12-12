function T = ajustar_seguidor(ruta)
%AJUSTAR_SEGUIDOR Compara parámetros del seguidor (experimentos de la memoria).
%   T = ajustar_seguidor('zigzag')
%   Cambia un parámetro cada vez y deja fijos los demás:
%     kw      ganancia de giro
%     ang_max 0.05 equivale a "girar y luego avanzar"; más alto, más combinado
%     r_paso  a qué distancia se da por alcanzado un waypoint
%   Guarda cada ensayo, la tabla (ajuste_<ruta>_fecha.csv) y la comparación (.png).
if nargin < 1, ruta = 'zigzag'; end
barrido = {'kw', [0.5 1 2 4 8]; 'ang_max', [0.05 0.4 0.8 1.2]; 'r_paso', [0.05 0.15 0.3 0.5]};

T = table();
for i = 1:size(barrido, 1)
    for x = barrido{i, 2}
        p = config_control();
        p.(barrido{i, 1}) = x;
        m = probar_seguidor(ruta, 'p', p, 'nombre', sprintf('%s_%g', barrido{i, 1}, x));
        fila = struct2table(m);
        T = [T; addvars(fila, string(barrido{i, 1}), x, 'Before', 1, ...
            'NewVariableNames', {'parametro', 'valor'})]; %#ok<AGROW>
    end
end

carpeta = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'resultados', 'control');
base = fullfile(carpeta, sprintf('ajuste_%s_%s', ruta, char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))));
writetable(T, [base '.csv']);
fig = figure('Name', 'Ajuste del seguidor', 'Position', [80 80 1100 600]);
defecto = config_control();
for i = 1:size(barrido, 1)
    F = T(T.parametro == barrido{i, 1}, :);
    for f = 1:2
        ax = subplot(2, 3, 3*(f-1) + i);
        if f == 1, y = F.tiempo; yl = 'tiempo (s)'; else, y = 100*F.lateral_max; yl = 'error lateral máximo (cm)'; end
        plot(ax, F.valor, y, 'o-', 'LineWidth', 1.5, 'MarkerFaceColor', 'auto'); grid(ax, 'on'); hold(ax, 'on');
        xline(ax, defecto.(barrido{i, 1}), 'k--', 'elegido');
        mal = ~F.llega | F.choques > 0;
        plot(ax, F.valor(mal), y(mal), 'rx', 'MarkerSize', 14, 'LineWidth', 2);
        xlabel(ax, barrido{i, 1}, 'Interpreter', 'none'); ylabel(ax, yl);
    end
end
sgtitle(sprintf('Ajuste en la ruta %s', ruta), 'Interpreter', 'none');
exportgraphics(fig, [base '.png'], 'Resolution', 200);
fprintf('Guardado %s (.csv y .png)\n', base);
end