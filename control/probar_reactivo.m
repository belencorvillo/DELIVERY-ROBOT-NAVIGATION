function T = probar_reactivo(escena, varargin)
%PROBAR_REACTIVO Escenarios del control reactivo (resultados/reactivo/).
%   probar_reactivo('contenedor')  contenedor en mitad de la calle
%   probar_reactivo('lados')       contenedor, llegando descentrado (7 salidas)
%   probar_reactivo('coche')       coche aparcado
%   probar_reactivo('peaton')      Persona3 cruza por delante
%   probar_reactivo('cruces')      lo mismo saliendo desde 13 sitios distintos,
%                                  para que el cruce pille al robot en cada punto
%   probar_reactivo('casas')       las 6 entregas con los 4 peatones
%   probar_reactivo('completo')    las 6 entregas con contenedor, coche y peatones
%   Acepta las opciones de probar_seguidor: 'tiempo_real', true, 'p', p...
y = -0.6;                                  % eje de la calle
T = table();
switch escena
    case 'contenedor'
        m = probar_seguidor('recta', 'sorpresa', true, 'nombre', escena, varargin{:});
        T = struct2table(m);
    case 'lados'
        for dy = 0.15 * (-3:3)             % corre la ruta entera hacia un lado
            m = probar_seguidor('recta', 'sorpresa', true, 'dy', dy, ...
                'nombre', sprintf('lado_%+.2f', dy), varargin{:});
            T = [T; struct2table(m)]; %#ok<AGROW>
        end
    case 'coche'
        m = probar_seguidor('coche', 'sorpresa', true, varargin{:});
        T = struct2table(m);
    case 'peaton'
        m = probar_seguidor('recta', 'peatones', 3, 'pose0', [1.5 y 0], 'nombre', escena, varargin{:});
        T = struct2table(m);
    case 'cruces'
        for x = 0:0.25:3
            m = probar_seguidor('recta', 'peatones', 3, 'pose0', [x y 0], ...
                'nombre', sprintf('cruce_%.2f', x), varargin{:});
            T = [T; struct2table(m)]; %#ok<AGROW>
        end
    case 'casas'
        for i = 0:5
            m = probar_seguidor(sprintf('casa_%d', i), 'peatones', 1:4, 'nombre', 'gente', varargin{:});
            T = [T; struct2table(m)]; %#ok<AGROW>
        end
    case 'completo'
        for i = 0:5
            m = probar_seguidor(sprintf('casa_%d', i), 'peatones', 1:4, 'sorpresa', true, ...
                'nombre', escena, varargin{:});
            T = [T; struct2table(m)]; %#ok<AGROW>
        end
    otherwise
        error('Escena desconocida: %s', escena);
end
end