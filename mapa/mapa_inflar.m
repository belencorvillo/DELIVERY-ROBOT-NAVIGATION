function B = mapa_inflar(A, radio_celdas)
%MAPA_INFLAR Dilata los obstáculos con un disco de radio 'radio_celdas'.
%   No necesita la Image Processing Toolbox (usa conv2).
r = ceil(radio_celdas);
[dx, dy] = meshgrid(-r:r, -r:r);
disco = double(dx.^2 + dy.^2 <= radio_celdas^2);
B = conv2(double(A), disco, 'same') > 0;
end
