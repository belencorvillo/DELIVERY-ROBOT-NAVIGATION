function sim = sim_iniciar(varargin)
%SIM_INICIAR Deja Apolo en un estado conocido y devuelve el struct 'sim'.
%   sim = sim_iniciar()                         -> todo por defecto
%   sim = sim_iniciar('peatones', [1 2], ...    -> qué peatones se mueven ([] = ninguno)
%                     'sorpresa', false, ...    -> quita contenedor y coche
%                     'pose', [x y th], ...     -> pose inicial del robot
%                     'refrescar', true, ...    -> apoloUpdate en cada paso (más lento)
%                     'tiempo_real', false)     -> espera para ir a velocidad real (vídeo)
%
%   Requisitos: Apolo abierto con entorno/urbanizacion.xml cargado y la
%   simulación en marcha (Run).
%
%   sim contiene: cfg, peatones, t, robot, laser, ultrasonidos, refrescar.

cfg = config_urbanizacion();
op = inputParser;
op.addParameter('peatones', 1:numel(cfg.peatones));
op.addParameter('sorpresa', true);
op.addParameter('pose', cfg.robot.pose_inicial);
op.addParameter('refrescar', true);
op.addParameter('tiempo_real', false);
op.parse(varargin{:});
o = op.Results;

if exist('apoloPlaceMRobot', 'file') ~= 2
    addpath(cfg.sim.ruta_apolo);
end

sim.cfg = cfg;
sim.t = 0;
sim.robot = cfg.robot.nombre;
sim.laser = cfg.robot.laser;
sim.ultrasonidos = cfg.robot.us_nombres;
sim.refrescar = o.refrescar;
sim.tiempo_real = o.tiempo_real;
sim.reloj = tic;

% Robot a la pose inicial y odometría a esa misma pose
ok = apoloPlaceMRobot(sim.robot, [o.pose(1), o.pose(2), 0], o.pose(3));
if ~ok
    warning('sim_iniciar:place', 'Apolo no ha podido colocar el robot en [%g %g].', o.pose(1), o.pose(2));
end
apoloResetOdometry(sim.robot, o.pose);

% Peatones
sim.peatones = peatones_crear(cfg, o.peatones);
peatones_colocar(sim.peatones);

% Obstáculos sorpresa
obstaculos_sorpresa(cfg, o.sorpresa);

apoloUpdate();
end
