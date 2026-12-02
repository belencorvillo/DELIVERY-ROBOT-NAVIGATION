function O = obstaculos_estaticos(cfg, incluir_sorpresa)
%OBSTACULOS_ESTATICOS Rectángulos [x0 x1 y0 y1] de todo lo que no se mueve.
%   O = obstaculos_estaticos(cfg)        -> lo que CONOCE el planificador
%                                           (vallas, casas, paquetería, tablón)
%   O = obstaculos_estaticos(cfg, true)  -> además los obstáculos sorpresa
%                                           (contenedor, coche): útil para
%                                           simular el láser o dibujar.
if nargin < 2, incluir_sorpresa = false; end
lim = cfg.limites;  g = cfg.valla.grosor;
O = struct('nombre', {}, 'rect', {}, 'conocido', {});
O(end+1) = struct('nombre', 'Valla_S', 'rect', [lim(1) lim(2) lim(3) lim(3)+g], 'conocido', true);
O(end+1) = struct('nombre', 'Valla_N', 'rect', [lim(1) lim(2) lim(4)-g lim(4)], 'conocido', true);
O(end+1) = struct('nombre', 'Valla_O', 'rect', [lim(1) lim(1)+g lim(3) lim(4)], 'conocido', true);
O(end+1) = struct('nombre', 'Valla_E', 'rect', [lim(2)-g lim(2) lim(3) lim(4)], 'conocido', true);
for c = cfg.casas
    O(end+1) = struct('nombre', sprintf('Casa_%d', c.id), 'rect', c.rect, 'conocido', true); %#ok<AGROW>
end
for p = paredes_paqueteria(cfg)
    O(end+1) = struct('nombre', p.nombre, 'rect', p.rect, 'conocido', true); %#ok<AGROW>
end
O(end+1) = struct('nombre', 'Tablon', 'rect', cfg.paqueteria.tablon, 'conocido', true);
if incluir_sorpresa
    for o = cfg.obstaculos_sorpresa
        O(end+1) = struct('nombre', o.nombre, 'rect', o.rect, 'conocido', false); %#ok<AGROW>
    end
end
end
