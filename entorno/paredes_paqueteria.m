function P = paredes_paqueteria(cfg)
%PAREDES_PAQUETERIA Rectángulos [x0 x1 y0 y1] de las paredes de la paquetería.
%   La pared este (x = rect(2)) tiene el hueco del portón cfg.paqueteria.porton.
r = cfg.paqueteria.rect;  g = cfg.paqueteria.grosor;  pt = cfg.paqueteria.porton;
P = struct('nombre', {}, 'rect', {});
P(end+1) = struct('nombre', 'Paq_N',  'rect', [r(1)-g, r(2)+g, r(4),   r(4)+g]);
P(end+1) = struct('nombre', 'Paq_S',  'rect', [r(1)-g, r(2)+g, r(3)-g, r(3)]);
P(end+1) = struct('nombre', 'Paq_O',  'rect', [r(1)-g, r(1),   r(3),   r(4)]);
P(end+1) = struct('nombre', 'Paq_E1', 'rect', [r(2),   r(2)+g, r(3),   pt(1)]);  % bajo el portón
P(end+1) = struct('nombre', 'Paq_E2', 'rect', [r(2),   r(2)+g, pt(2),  r(4)]);   % sobre el portón
end
