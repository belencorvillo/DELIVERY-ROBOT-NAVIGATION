function [bloqueado, libre] = detectar_frontal(us, r_dest, p)
%DETECTAR_FRONTAL ¿Hay algo que impida avanzar? (ultrasonidos)
%   [bloqueado, libre] = detectar_frontal(us, r_dest, p)
%     us    : z.ultrasonidos, en el orden de cfg.robot.us_nombres
%     r_dest: distancia que falta hasta el destino [m], o inf si aún no es el
%             último tramo
%     p     : config_control
%   Hay dos umbrales para que no parpadee: se bloquea por debajo del corto y
%   solo se libera por encima del largo. Entre los dos, ninguno es cierto.
frente = us(1);                 % us_f
diag_  = min(us(2), us(3));     % us_fi, us_fd (a +-0.5 rad)

% Al llegar a una casa, la puerta queda delante y no es un obstáculo: solo
% cuenta lo que esté ANTES del sitio que va a ocupar el robot.
tope = r_dest + p.margen_dest;

bloqueado = frente < min(p.d_parar, tope)  || diag_ < p.d_diag;
libre     = frente > min(p.d_seguir, tope) && diag_ > p.d_diag_seguir;
end