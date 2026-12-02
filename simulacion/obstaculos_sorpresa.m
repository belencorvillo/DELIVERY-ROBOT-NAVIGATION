function obstaculos_sorpresa(cfg, activar)
%OBSTACULOS_SORPRESA Pone o quita el contenedor y el coche.
%   obstaculos_sorpresa(cfg, true)   -> en su sitio (config_urbanizacion)
%   obstaculos_sorpresa(cfg, false)  -> fuera del mundo (para calibrar)
%
%   Los prismas se definen en el XML con coordenadas absolutas, así que su
%   "posición" es un desplazamiento: [0 0 0] = en su sitio.
for k = 1:numel(cfg.obstaculos_sorpresa)
    o = cfg.obstaculos_sorpresa(k);
    if activar
        d = [0 0 0];
    else
        d = [cfg.lugar_aparcamiento(1) - o.rect(1), cfg.lugar_aparcamiento(2) - 2*k - o.rect(3), 0];
    end
    apoloPlace(o.nombre, d, [0 0 0], '');   % el '' es necesario (ver peatones_colocar)
end
end
