function cfg = config_urbanizacion()
%CONFIG_URBANIZACION Única fuente de verdad de la geometría del entorno.
%   cfg = config_urbanizacion() devuelve un struct con todo lo que define la
%   urbanización: límites, calle, aceras, casas, paquetería, balizas,
%   obstáculos sorpresa, peatones y robot.
%
%   Lo usan:
%     - generar_xml.m        -> escribe el XML que se abre en Apolo
%     - mapa_ocupacion.m     -> mapa del planificador (solo lo ESTÁTICO conocido)
%     - dibujar_urbanizacion -> figuras para la memoria
%     - peatones_*.m         -> rutas de las personas
%
%   Si cambias algo aquí, vuelve a ejecutar generar_xml y recarga el XML en Apolo.
%
%   Unidades: metros, radianes, segundos. Mismo sistema de coordenadas que el
%   trabajo de IA (DELIVERY-ROBOT-AI): origen en el centro del tablón de la
%   paquetería, calle a lo largo del eje X.

%% Matrículas (OBLIGATORIO antes de calibrar)
% Las varianzas de odometría y sensores que simula Apolo dependen de estos
% números. Poned los de los TRES miembros (número entero, sin letras).
cfg.matriculas = [260976 261090 260887];   % TODO: rellenar con las matrículas reales

%% Límites del mundo [xmin xmax ymin ymax]
cfg.limites = [-2.5 19.5 -6.5 5.5];
cfg.valla.grosor = 0.1;
cfg.valla.altura = 1.0;

%% Calle (calzada) y aceras [x0 x1 y0 y1]
cfg.calle      = [1.0 18.5 -2.2 1.0];      % eje central en y = -0.6
cfg.calle_eje_y = -0.6;
cfg.acera_norte = [1.0 18.5  1.0  1.8];
cfg.acera_sur   = [1.0 18.5 -3.0 -2.2];
% Pasos de cebra (solo decoración en el suelo) [x0 x1]
cfg.pasos_cebra = [3.5 4.5; 15.0 16.0];

%% Casas
% Fachada a 0.2 m de la acera (jardincito). Punto de entrega 0.5 m delante de
% la puerta, sobre la acera.
xs      = [5 9 13 5 9 13];
lados   = 'NNNSSS';
colores = [0.85 0.25 0.25;   % casa_0 roja
           0.30 0.70 0.30;   % casa_1 verde
           0.25 0.45 0.85;   % casa_2 azul
           0.90 0.80 0.25;   % casa_3 amarilla
           0.95 0.55 0.20;   % casa_4 naranja
           0.60 0.35 0.75];  % casa_5 morada
nombres_color = {'roja','verde','azul','amarilla','naranja','morada'};
ancho = 2.4; fondo = 2.6; altura = 2.5;
for i = 1:6
    c.id     = i - 1;                       % casa_0 ... casa_5 (como en IA)
    c.nombre = sprintf('casa_%d', i - 1);
    c.color_nombre = nombres_color{i};
    c.color  = colores(i, :);
    c.lado   = lados(i);
    c.altura = altura;
    if lados(i) == 'N'
        y0 = 2.0; y1 = y0 + fondo;          % puerta mirando al sur (y = 2.0)
        c.puerta  = [xs(i), y0];
        c.entrega = [xs(i), y0 - 0.5];
        c.yaw_entrega = pi/2;               % robot mirando a la puerta
    else
        y1 = -3.2; y0 = y1 - fondo;         % puerta mirando al norte (y = -3.2)
        c.puerta  = [xs(i), y1];
        c.entrega = [xs(i), y1 + 0.5];
        c.yaw_entrega = -pi/2;
    end
    c.rect = [xs(i) - ancho/2, xs(i) + ancho/2, y0, y1];
    cfg.casas(i) = c; %#ok<AGROW>
end

%% Paquetería (recinto con portón estrecho en la pared este)
cfg.paqueteria.rect   = [-2.0 0.8 -2.0 1.2];   % interior aprox. de las paredes
cfg.paqueteria.grosor = 0.1;
cfg.paqueteria.altura = 1.0;
% Hueco del portón sobre la pared este (x = 0.8), en coordenada y [y0 y1].
% Ancho 0.8 m; el Pioneer3AT mide ~0.5 m de ancho -> ~15 cm por lado.
% Para hacerlo más difícil, estrechadlo (p. ej. [-0.95 -0.25] = 0.7 m).
cfg.paqueteria.porton = [-1.0 -0.2];
% Tablón de paquetes (obstáculo estático), centrado en el origen
cfg.paqueteria.tablon = [-0.3 0.3 -0.16 0.16];
cfg.paqueteria.tablon_altura = 0.7;
cfg.recogida = [0, -0.6];          % punto de recogida (centrado con el portón)

%% Robot
cfg.robot.nombre = 'Marvin';
cfg.robot.pose_inicial = [0, -0.6, 0];   % [x y theta], en la paquetería mirando al portón
% Pioneer3AT real: ~0.51 m de largo x ~0.50 m de ancho (medidlo en Apolo).
cfg.robot.semiancho = 0.25;              % usado para inflar el mapa del planificador
cfg.robot.radio = 0.36;                  % radio circunscrito: distancia de seguridad del reactivo
% OJO: si inflarais con el radio circunscrito (0.36 + margen) el portón de
% 0.8 m quedaría cerrado en el espacio de configuraciones.
cfg.robot.laser = 'LMS100';
cfg.robot.laser_pos = [0.1 0 0.4];       % posición del láser respecto al robot
% Ultrasonidos: nombre, ángulo respecto al eje del robot
cfg.robot.us_angulos = [0, 0.5, -0.5, 1.0, -1.0, pi/2, -pi/2, pi];
cfg.robot.us_nombres = {'us_f','us_fi','us_fd','us_ii','us_dd','us_i','us_d','us_t'};
cfg.robot.us_radio_montaje = 0.22;       % distancia del centro al sensor
cfg.robot.us_cono = 0.3;                 % apertura del cono [rad]
cfg.robot.us_rango = [0.05 3.0];         % [min max] en metros

%% Balizas reflectantes (farolas) [mark_id x y]
% En el bordillo de cada acera, alternando lados, más dos en la paquetería y
% una al fondo de la calle. Para estudiar la influencia del número de
% balizas en el EKF, basta con quitar filas y regenerar el XML.
cfg.balizas = [ 1   3.0   1.05;
                2  11.0   1.05;
                3  17.0   1.05;
                4   7.0  -2.25;
                5  15.0  -2.25;
                6  -1.8   1.0;
                7  -1.8  -1.8;
                8  19.2  -0.6 ];
cfg.balizas_altura = 0.2;   % como en el ejemplo de la asignatura

%% Obstáculos sorpresa (están en Apolo pero NO en el mapa del planificador)
o1.nombre = 'Contenedor'; o1.rect = [6.3 6.9 -0.9 -0.3];  o1.altura = 1.1; o1.color = [0.2 0.5 0.2];
o2.nombre = 'Coche';      o2.rect = [10.0 12.0 0.25 0.95]; o2.altura = 0.9; o2.color = [0.7 0.1 0.1];
cfg.obstaculos_sorpresa = [o1 o2];
cfg.lugar_aparcamiento = [-6, 0];   % fuera del mundo: donde se "guardan" al desactivarlos

%% Peatones (obstáculos dinámicos)
% modo 'idavuelta': recorren la ruta y vuelven; 'bucle': cierran el polígono.
% espera: segundos parados en cada extremo (idavuelta) o en cada vértice (bucle).
p = struct('nombre', {}, 'ruta', {}, 'velocidad', {}, 'espera', {}, 'modo', {}, 'color', {});
p(1).nombre = 'Persona1'; p(1).ruta = [2.0 1.4; 18.0 1.4];             % acera norte
p(1).velocidad = 0.5; p(1).espera = 2; p(1).modo = 'idavuelta'; p(1).color = [0.9 0.6 0.1];
p(2).nombre = 'Persona2'; p(2).ruta = [18.0 -2.6; 2.0 -2.6];           % acera sur
p(2).velocidad = 0.6; p(2).espera = 1; p(2).modo = 'idavuelta'; p(2).color = [0.1 0.6 0.8];
p(3).nombre = 'Persona3'; p(3).ruta = [4.0 -2.6; 4.0 1.4];             % cruza por el paso de cebra
p(3).velocidad = 0.7; p(3).espera = 4; p(3).modo = 'idavuelta'; p(3).color = [0.8 0.2 0.6];
p(4).nombre = 'Persona4'; p(4).ruta = [13.0 1.4; 15.5 1.4; 15.5 -2.6; 13.0 -2.6]; % da vueltas y cruza
p(4).velocidad = 0.8; p(4).espera = 0; p(4).modo = 'bucle'; p(4).color = [0.5 0.5 0.1];
cfg.peatones = p;
cfg.peaton.radio  = 0.2;     % cuerpo cilíndrico
cfg.peaton.altura = 1.3;
cfg.peaton.radio_cabeza = 0.15;
% Los peatones "educados" se paran si el robot está a menos de esta distancia
% de su siguiente posición (evita que Apolo los meta dentro del robot).
cfg.peaton.distancia_cortesia = 0.75;

%% Simulación
cfg.sim.dt = 0.1;                         % periodo de muestreo [s]
cfg.sim.ruta_apolo = 'C:\Program Files\Apolo\Matlab';
end
