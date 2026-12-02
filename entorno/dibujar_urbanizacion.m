function ax = dibujar_urbanizacion(cfg, ax, peatones)
%DIBUJAR_URBANIZACION Vista cenital del entorno (para depurar y para la memoria).
%   dibujar_urbanizacion()                 -> figura nueva
%   dibujar_urbanizacion(cfg, ax)          -> sobre unos ejes
%   dibujar_urbanizacion(cfg, ax, P)       -> además los peatones P (peatones_crear)
if nargin < 1 || isempty(cfg), cfg = config_urbanizacion(); end
if nargin < 2 || isempty(ax), figure('Name', 'Urbanizacion'); ax = gca; end
if nargin < 3, peatones = []; end
hold(ax, 'on'); axis(ax, 'equal');
lim = cfg.limites;
rect = @(r, col, varargin) patch(ax, r([1 2 2 1]), r([3 3 4 4]), col, varargin{:});

rect(lim, [0.80 0.90 0.75], 'EdgeColor', 'none');
rect(cfg.calle, [0.55 0.55 0.58], 'EdgeColor', 'none');
rect(cfg.acera_norte, [0.85 0.84 0.80], 'EdgeColor', 'none');
rect(cfg.acera_sur,   [0.85 0.84 0.80], 'EdgeColor', 'none');
for k = 1:size(cfg.pasos_cebra, 1)
    rect([cfg.pasos_cebra(k, :) cfg.calle(3:4)], [0.95 0.95 0.95], 'EdgeColor', 'none', 'FaceAlpha', 0.6);
end
plot(ax, cfg.calle(1:2), cfg.calle_eje_y * [1 1], 'w--');

for o = obstaculos_estaticos(cfg, false)
    rect(o.rect, [0.45 0.38 0.30], 'EdgeColor', 'k');
end
for c = cfg.casas
    rect(c.rect, c.color, 'EdgeColor', 'k');
    text(ax, mean(c.rect(1:2)), mean(c.rect(3:4)), c.nombre, 'HorizontalAlignment', 'center', 'Interpreter', 'none');
    plot(ax, c.entrega(1), c.entrega(2), 'bo', 'MarkerFaceColor', 'b');
end
for o = cfg.obstaculos_sorpresa
    rect(o.rect, [1 0.8 0.3], 'EdgeColor', [0.8 0.5 0], 'LineStyle', '--');
    text(ax, mean(o.rect(1:2)), mean(o.rect(3:4)), o.nombre, 'HorizontalAlignment', 'center', 'FontSize', 7);
end
b = cfg.balizas;
plot(ax, b(:, 2), b(:, 3), 'd', 'Color', [0.85 0.35 0.1], 'MarkerFaceColor', [0.95 0.45 0.15], 'MarkerSize', 8);
text(ax, b(:, 2) + 0.2, b(:, 3) + 0.25, compose('LM%d', b(:, 1)), 'FontSize', 7);

for p = cfg.peatones
    plot(ax, p.ruta(:, 1), p.ruta(:, 2), ':', 'Color', p.color, 'LineWidth', 1.2);
end
if ~isempty(peatones)
    for p = peatones
        if p.activo
            th = linspace(0, 2*pi, 20);
            fill(ax, p.pos(1) + cfg.peaton.radio*cos(th), p.pos(2) + cfg.peaton.radio*sin(th), 'm');
        end
    end
end

r = cfg.robot.pose_inicial;
quiver(ax, r(1), r(2), 0.5*cos(r(3)), 0.5*sin(r(3)), 0, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);
plot(ax, cfg.recogida(1), cfg.recogida(2), 'ks');
xlim(ax, lim(1:2)); ylim(ax, lim(3:4));
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)');
title(ax, 'Urbanizacion: casas, paqueteria, balizas (rombos) y rutas de peatones');
end
