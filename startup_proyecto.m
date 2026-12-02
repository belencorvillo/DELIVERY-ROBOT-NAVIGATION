%STARTUP_PROYECTO Añade al path las carpetas del proyecto y las funciones de Apolo.
%   Ejecutadlo una vez al abrir MATLAB (desde la raíz del repo).
raiz = fileparts(mfilename('fullpath'));
addpath(fullfile(raiz, 'entorno'), fullfile(raiz, 'simulacion'), fullfile(raiz, 'mapa'), ...
        fullfile(raiz, 'herramientas'), fullfile(raiz, 'calibracion'), ...
        fullfile(raiz, 'localizacion'), fullfile(raiz, 'control'), fullfile(raiz, 'planificacion'));
cfg_ = config_urbanizacion();
if exist(cfg_.sim.ruta_apolo, 'dir')
    addpath(cfg_.sim.ruta_apolo);
else
    warning('No encuentro Apolo en %s: cambiad cfg.sim.ruta_apolo en config_urbanizacion.m', cfg_.sim.ruta_apolo);
end
clear raiz cfg_
