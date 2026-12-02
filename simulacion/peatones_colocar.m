function peatones_colocar(P)
%PEATONES_COLOCAR Mueve en Apolo cada peatón a su posición actual.
%   Los inactivos se colocan en su sitio de aparcamiento (fuera del mundo).
%   No llama a apoloUpdate: lo hace sim_paso una vez por paso.
%   OJO: apoloPlace de Apolo falla si no se le pasa el 4º argumento (mundo):
%   comprueba nargin==4 en vez de nargin==3. Por eso se pasa '' siempre.
for i = 1:numel(P)
    apoloPlace(P(i).nombre, [P(i).pos(1), P(i).pos(2), 0], [0, 0, P(i).yaw], '');
end
end
