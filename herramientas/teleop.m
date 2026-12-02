function datos = teleop(varargin)
%TELEOP Mueve el robot con el teclado y registra todos los sensores.
%   datos = teleop()                          -> con peatones y obstáculos
%   datos = teleop('peatones', [], 'sorpresa', false)   -> mundo vacío (calibrar)
%   (acepta las mismas opciones que sim_iniciar)
%
%   Teclas (con la ventana de la figura seleccionada):
%     flechas arriba/abajo : más / menos velocidad lineal
%     flechas izq/dcha     : más / menos velocidad angular
%     espacio              : parar        q : terminar
%
%   Devuelve y guarda en datos/teleop_AAAAMMDD_HHMMSS.mat:
%     datos.t, .odometria (Nx3), .real (Nx3), .u (Nx2 consignas v,w),
%     .balizas {N}, .ultrasonidos (NxK), .laser {N}
%   Es lo que necesitan la calibración y la prueba del EKF por teleoperación.

sim = sim_iniciar(varargin{:});
cfg = sim.cfg;
dv = 0.05; dw = 0.1; vmax = 0.6; wmax = 1.0;

fig = figure('Name', 'Teleoperacion (q = salir)', 'KeyPressFcn', @tecla);
ax = dibujar_urbanizacion(cfg, gca);
h_real = plot(ax, nan, nan, 'k-', 'LineWidth', 1.5);
h_odo  = plot(ax, nan, nan, 'r-');
h_pe   = plot(ax, nan, nan, 'mo', 'MarkerFaceColor', 'm', 'MarkerSize', 8);
legend([h_real h_odo], {'real', 'odometria'}, 'Location', 'northeastoutside');
estado.v = 0; estado.w = 0; estado.salir = false;
setappdata(fig, 'estado', estado);

datos = struct('t', [], 'odometria', [], 'real', [], 'u', [], ...
               'balizas', {{}}, 'ultrasonidos', [], 'laser', {{}});
while ishandle(fig)
    e = getappdata(fig, 'estado');
    if e.salir, break; end
    [sim, ok] = sim_paso(sim, e.v, e.w);
    if ~ok, title(ax, 'CHOQUE'); end
    z = sensores_leer(sim);
    datos.t(end+1, 1) = z.t;
    datos.odometria(end+1, :) = z.odometria;
    datos.real(end+1, :) = z.real;
    datos.u(end+1, :) = [e.v e.w];
    datos.balizas{end+1, 1} = z.balizas;
    datos.ultrasonidos(end+1, :) = z.ultrasonidos(:)';
    datos.laser{end+1, 1} = z.laser;

    set(h_real, 'XData', datos.real(:, 1), 'YData', datos.real(:, 2));
    set(h_odo,  'XData', datos.odometria(:, 1), 'YData', datos.odometria(:, 2));
    pe = reshape([sim.peatones([sim.peatones.activo]).pos], 2, [])';
    if ~isempty(pe), set(h_pe, 'XData', pe(:, 1), 'YData', pe(:, 2)); end
    title(ax, sprintf('t = %.1f s   v = %.2f m/s   w = %.2f rad/s   balizas vistas: %d', ...
        sim.t, e.v, e.w, numel(z.balizas.id)));
    drawnow limitrate;
end
if ishandle(fig), close(fig); end

carpeta = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'datos');
if ~exist(carpeta, 'dir'), mkdir(carpeta); end
f = fullfile(carpeta, ['teleop_' datestr(now, 'yyyymmdd_HHMMSS') '.mat']); %#ok<TNOW1,DATST>
save(f, 'datos');
fprintf('Guardado %s (%d muestras)\n', f, numel(datos.t));

    function tecla(src, ev)
        s = getappdata(src, 'estado');
        switch ev.Key
            case 'uparrow',    s.v = min(s.v + dv, vmax);
            case 'downarrow',  s.v = max(s.v - dv, -vmax);
            case 'leftarrow',  s.w = min(s.w + dw, wmax);
            case 'rightarrow', s.w = max(s.w - dw, -wmax);
            case 'space',      s.v = 0; s.w = 0;
            case 'q',          s.salir = true;
        end
        setappdata(src, 'estado', s);
    end
end
