function z = sensores_leer(sim)
%SENSORES_LEER Lee todos los sensores del robot en un struct.
%   z.odometria    [x y theta]   (con ruido, desde el último reset)
%   z.balizas      struct id/angle/distance de las balizas visibles por el láser
%   z.laser        vector de distancias del barrido (de ángulo menor a mayor)
%   z.ultrasonidos vector, en el orden de cfg.robot.us_nombres
%   z.real         [x y theta] VERDAD del simulador: solo para evaluar y
%                  calibrar, NUNCA como entrada de localización o control.
z.t = sim.t;
z.odometria = apoloGetOdometry(sim.robot);
z.balizas = apoloGetLaserLandMarks(sim.laser);
z.laser = apoloGetLaserData(sim.laser);
z.ultrasonidos = apoloGetAllultrasonicSensors(sim.robot);
r = apoloGetLocationMRobot(sim.robot);
z.real = [r(1), r(2), r(4)];
end
