function T = ajustar_reactivo()
%AJUSTAR_REACTIVO Barrido de los parámetros del bordeo, de uno en uno.
%   Cada valor se prueba en tres rutas con obstáculos y sin peatones: el
%   contenedor de frente, el coche y la entrega en casa_2 (rodea los dos).
%   Los demás parámetros se dejan como en config_control.
%   Se guarda en resultados/ajuste_reactivo/.
barrido = {'kd_bordeo', [0 0.5 1 1.5 3 4]
           'd_bordeo',  [0.50 0.55 0.65 0.75 0.85]
           'media_via', [0.30 0.35 0.40 0.45 0.50 0.60]
           't_espera',  [0 1 3 6]};
rutas = {'recta', 'coche', 'casa_2'};
T = table();
for i = 1:size(barrido, 1)
    for valor = barrido{i, 2}
        p = config_control();
        p.(barrido{i, 1}) = valor;
        M = zeros(3, 5);                       % llega, tiempo, holgura, choques, temblor
        for j = 1:3
            [m, d] = probar_seguidor(rutas{j}, 'sorpresa', true, 'p', p, 'tmax', 120, ...
                'nombre', sprintf('ajuste_%s_%g', barrido{i, 1}, valor));
            q = strcmp(d.estado, 'BORDEAR') & d.u(:, 1) > 0;
            dw = diff(d.u(:, 2));              % cambios de giro de un paso al siguiente
            M(j, :) = [m.llega m.tiempo m.holgura_min m.choques ...
                       mean(abs(dw(q(1:end-1) & q(2:end))))];
        end
        T = [T; table(string(barrido{i, 1}), valor, sum(M(:, 1)), sum(M(:, 2)), ...
            min(M(:, 3)), sum(M(:, 4)), mean(M(:, 5), 'omitnan'), 'VariableNames', ...
            {'parametro', 'valor', 'llegan', 'tiempo', 'holgura_min', 'choques', 'temblor'})]; %#ok<AGROW>
        disp(T(end, :));
    end
end
guardar_experimento('ajuste_reactivo', 'barrido', struct('tabla', T), ...
    struct('filas', height(T)), config_control());
end
