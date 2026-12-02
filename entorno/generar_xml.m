function fichero = generar_xml(cfg, fichero)
%GENERAR_XML Escribe el entorno de Apolo a partir de config_urbanizacion.
%   generar_xml()                 -> entorno/urbanizacion.xml
%   generar_xml(cfg, 'otro.xml')  -> con otra configuración / otro fichero
%
%   Después: en Apolo, File > Open > urbanizacion.xml (si ya estaba abierto,
%   cerrad el mundo y volvedlo a abrir).

if nargin < 1 || isempty(cfg), cfg = config_urbanizacion(); end
if nargin < 2 || isempty(fichero)
    fichero = fullfile(fileparts(mfilename('fullpath')), 'urbanizacion.xml');
end
if all(cfg.matriculas == 0)
    warning('generar_xml:matriculas', ...
        'Las matrículas están a 0: rellenadlas en config_urbanizacion antes de calibrar.');
end

L = {};
add = @(varargin) sprintf(varargin{:});
L{end+1} = '<?xml version="1.0" encoding="UTF-8"?>';
L{end+1} = '<!-- GENERADO por entorno/generar_xml.m: no editar a mano, cambiad config_urbanizacion.m -->';
L{end+1} = '<root>';
L{end+1} = '  <World>';

%% Matrículas
L{end+1} = '    <WorldInfo name="GNR 2026/27 - Robot repartidor en urbanizacion">';
for m = cfg.matriculas(:)'
    L{end+1} = add('      <RegisterNumber number="%d"/>', m);
end
L{end+1} = '    </WorldInfo>';

%% Suelo: césped, calzada, aceras, pasos de cebra, suelo de la paquetería
lim = cfg.limites;
L{end+1} = '    <FaceSetPart name="Suelo">';
L = [L, cara_suelo(lim, 0.000, [0.55 0.70 0.45])];                 % césped
L = [L, cara_suelo(cfg.calle, 0.002, [0.35 0.35 0.38])];           % calzada
L = [L, cara_suelo(cfg.acera_norte, 0.004, [0.78 0.76 0.72])];     % aceras
L = [L, cara_suelo(cfg.acera_sur,   0.004, [0.78 0.76 0.72])];
L = [L, cara_suelo(cfg.paqueteria.rect, 0.002, [0.70 0.65 0.55])]; % paquetería
for k = 1:size(cfg.pasos_cebra, 1)                                  % rayas blancas
    x0 = cfg.pasos_cebra(k, 1); x1 = cfg.pasos_cebra(k, 2);
    for y = cfg.calle(3) + 0.15 : 0.5 : cfg.calle(4) - 0.3
        L = [L, cara_suelo([x0 x1 y y + 0.25], 0.006, [0.95 0.95 0.95])]; %#ok<AGROW>
    end
end
% Línea discontinua del eje de la calle
for x = cfg.calle(1) + 0.5 : 1.5 : cfg.calle(2) - 0.8
    L = [L, cara_suelo([x x + 0.8 cfg.calle_eje_y - 0.03 cfg.calle_eje_y + 0.03], 0.006, [0.95 0.95 0.95])]; %#ok<AGROW>
end
L{end+1} = '    </FaceSetPart>';

%% Vallas perimetrales (para que el láser siempre vea algo)
g = cfg.valla.grosor; h = cfg.valla.altura; col = [0.45 0.35 0.25];
L = [L, prisma('Valla_S', [lim(1) lim(2) lim(3) lim(3) + g], h, col)];
L = [L, prisma('Valla_N', [lim(1) lim(2) lim(4) - g lim(4)], h, col)];
L = [L, prisma('Valla_O', [lim(1) lim(1) + g lim(3) lim(4)], h, col)];
L = [L, prisma('Valla_E', [lim(2) - g lim(2) lim(3) lim(4)], h, col)];

%% Casas
for c = cfg.casas
    L = [L, prisma(sprintf('Casa_%d', c.id), c.rect, c.altura, c.color)]; %#ok<AGROW>
end

%% Paquetería: paredes + portón + tablón
for p = paredes_paqueteria(cfg)
    L = [L, prisma(p.nombre, p.rect, cfg.paqueteria.altura, [0.55 0.45 0.35])]; %#ok<AGROW>
end
L = [L, prisma('Tablon', cfg.paqueteria.tablon, cfg.paqueteria.tablon_altura, [0.6 0.4 0.2])];

%% Obstáculos sorpresa (no están en el mapa del planificador)
for o = cfg.obstaculos_sorpresa
    L = [L, prisma(o.nombre, o.rect, o.altura, o.color)]; %#ok<AGROW>
end

%% Peatones: cilindro (cuerpo) + esfera (cabeza), agrupados para moverlos juntos
for p = cfg.peatones
    x = p.ruta(1, 1); y = p.ruta(1, 2);
    L{end+1} = add('    <ComposedEntity name="%s">', p.nombre); %#ok<AGROW>
    L{end+1} = add('      <position>{%.3f,%.3f,0}</position>', x, y); %#ok<AGROW>
    L{end+1} = add('      <CylindricalPart name="%s_cuerpo" height="%.3f" radius="%.3f">', ...
        p.nombre, cfg.peaton.altura, cfg.peaton.radio); %#ok<AGROW>
    L{end+1} = add('        <colour r="%.2f" g="%.2f" b="%.2f"/>', p.color); %#ok<AGROW>
    L{end+1} = '      </CylindricalPart>'; %#ok<AGROW>
    L{end+1} = add('      <SpherePart name="%s_cabeza" radius="%.3f">', p.nombre, cfg.peaton.radio_cabeza); %#ok<AGROW>
    L{end+1} = add('        <position>{0,0,%.3f}</position>', cfg.peaton.altura + cfg.peaton.radio_cabeza); %#ok<AGROW>
    L{end+1} = '        <colour r="0.95" g="0.80" b="0.65"/>'; %#ok<AGROW>
    L{end+1} = '      </SpherePart>'; %#ok<AGROW>
    L{end+1} = '    </ComposedEntity>'; %#ok<AGROW>
end

%% Robot y sensores
r = cfg.robot;
L{end+1} = add('    <Pioneer3ATSim name="%s">', r.nombre);
L{end+1} = add('      <orientation>{0,0,%.4f}</orientation>', r.pose_inicial(3));
L{end+1} = add('      <position>{%.3f,%.3f,0}</position>', r.pose_inicial(1:2));
L{end+1} = '    </Pioneer3ATSim>';
L{end+1} = add('    <LMS100Sim name="%s" linkTo="$%s$">', r.laser, r.nombre);
L{end+1} = add('      <position>{%.3f,%.3f,%.3f}</position>', r.laser_pos);
L{end+1} = '      <colour r="0" g="1" b="0"/>';
L{end+1} = '    </LMS100Sim>';
for k = 1:numel(r.us_angulos)
    a = r.us_angulos(k);
    L{end+1} = add('    <UltrasonicSensor name="%s" linkTo="$%s$" conusAngle="%.3f" minRange="%.2f" maxRange="%.2f">', ...
        r.us_nombres{k}, r.nombre, r.us_cono, r.us_rango); %#ok<AGROW>
    L{end+1} = add('      <orientation>{0,-0.1,%.4f}</orientation>', a); %#ok<AGROW>
    L{end+1} = add('      <position>{%.3f,%.3f,0.2}</position>', ...
        r.us_radio_montaje * cos(a), r.us_radio_montaje * sin(a)); %#ok<AGROW>
    L{end+1} = '      <colour r="0" g="0" b="1"/>'; %#ok<AGROW>
    L{end+1} = '    </UltrasonicSensor>'; %#ok<AGROW>
end

%% Balizas
for k = 1:size(cfg.balizas, 1)
    b = cfg.balizas(k, :);
    L{end+1} = add('    <LandMark name="LM%d" mark_id="%d">', b(1), b(1)); %#ok<AGROW>
    L{end+1} = add('      <position>{%.3f,%.3f,%.3f}</position>', b(2), b(3), cfg.balizas_altura); %#ok<AGROW>
    L{end+1} = '    </LandMark>'; %#ok<AGROW>
end

L{end+1} = '  </World>';
L{end+1} = '</root>';

fid = fopen(fichero, 'w', 'n', 'UTF-8');
assert(fid > 0, 'No se puede escribir %s', fichero);
fprintf(fid, '%s\n', L{:});
fclose(fid);
fprintf('XML escrito en %s\n', fichero);
end

%% ------------------------------------------------------------------ helpers
function L = cara_suelo(rect, z, col)
% Cara horizontal rectangular [x0 x1 y0 y1] a la altura z
L = {'      <face>', ...
     sprintf('        <colour r="%.2f" g="%.2f" b="%.2f"/>', col), ...
     sprintf('        <vertex>{%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f}</vertex>', ...
        rect(1), rect(3), z, rect(2), rect(3), z, rect(2), rect(4), z, rect(1), rect(4), z), ...
     '      </face>'};
end

function L = prisma(nombre, rect, altura, col)
% Bloque de base rectangular [x0 x1 y0 y1] extruido 'altura' desde el suelo
L = {sprintf('    <PrismaticPart name="%s" height="%.3f">', nombre, altura), ...
     sprintf('      <colour r="%.2f" g="%.2f" b="%.2f"/>', col), ...
     '      <face>', ...
     sprintf('        <vertex>{%.3f,%.3f,0} {%.3f,%.3f,0} {%.3f,%.3f,0} {%.3f,%.3f,0}</vertex>', ...
        rect(1), rect(3), rect(2), rect(3), rect(2), rect(4), rect(1), rect(4)), ...
     '      </face>', ...
     '    </PrismaticPart>'};
end
