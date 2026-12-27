function [Xk, Pk] = ekf_paso(Xk_1, Pk_1, delta_odo, z_balizas, cfg, params)

    d    = delta_odo(1);
    giro = delta_odo(2);

    % Prediccion del estado
    X_k = [Xk_1(1) + d * cos(Xk_1(3) + giro / 2);
           Xk_1(2) + d * sin(Xk_1(3) + giro / 2);
           Xk_1(3) + giro];

    Ak = [1, 0, -d * sin(Xk_1(3) + giro / 2);
          0, 1,  d * cos(Xk_1(3) + giro / 2);
          0, 0,  1];

    Bk = [cos(Xk_1(3) + giro / 2), -0.5 * d * sin(Xk_1(3) + giro / 2);
          sin(Xk_1(3) + giro / 2),  0.5 * d * cos(Xk_1(3) + giro / 2);
          0,          1];
    
    cd = params.odom.cd;
    cb = params.odom.cb;
    Qk_1 = diag([(cd * d)^2, (cb * giro)^2]);
    

    P_k = Ak * Pk_1 * Ak' + Bk * Qk_1 * Bk';
    P_k = 0.5 * (P_k + P_k');


    if isempty(z_balizas) || isempty(cfg.balizas)
        Xk = X_k;  
        Pk = P_k;
        return;
    end

    l_xy = cfg.robot.laser_pos(1:2)';
    dz = cfg.robot.laser_pos(3) - cfg.balizas_altura;
    
    p_laser  = X_k(1:2) + [cos(X_k(3)), -sin(X_k(3)); sin(X_k(3)), cos(X_k(3))] * l_xy;
    dp_laser = [-sin(X_k(3)), -cos(X_k(3)); cos(X_k(3)), -sin(X_k(3))] * l_xy;


    Ri = params.sens.R;
    umbral_chi2 = 9.2103;

    % Prediccion de la medida, observacion y comparacion (baliza a baliza)
    Yk = [];
    Hk = [];
    Rk = [];
    
    for i = 1:numel(z_balizas.id)
        idx = find(cfg.balizas(:, 1) == z_balizas.id(i), 1);
        if isempty(idx), continue; end

        tx = cfg.balizas(idx, 2);
        ty = cfg.balizas(idx, 3);
        dx = tx - p_laser(1);
        dy = ty - p_laser(2);
        dist2 = dx^2 + dy^2;
        if dist2 < 1e-9, continue; end

        % Prediccion de la medida
        d_pred = sqrt(dist2 + dz^2);

        Zk_pred = [d_pred;
                   atan2(dy, dx) - X_k(3)];

        Hi = [-dx/d_pred, -dy/d_pred, -(dx*dp_laser(1) + dy*dp_laser(2))/d_pred;
               dy/dist2,   -dx/dist2,    (dy*dp_laser(1) - dx*dp_laser(2))/dist2 - 1];

        % Observacion
        Zk = [z_balizas.distance(i);
              z_balizas.angle(i)];

        % Comparación
        Yi = [Zk(1) - Zk_pred(1);
              Zk(2) - Zk_pred(2)];
        if Yi(2) > pi
            Yi(2) = Yi(2) - 2*pi;
        end
        if Yi(2) < (-pi)
            Yi(2) = Yi(2) + 2*pi;
        end

        % Gating de Mahalanobis (chi^2, 2 g.l.)
        Si = Hi * P_k * Hi' + Ri;
        if ~isfinite(Yi' * (Si \ Yi)) || (Yi' * (Si \ Yi)) > umbral_chi2
            continue;
        end

        Yk = [Yk;
              Yi];
        Hk = [Hk; 
              Hi];

        Rk = blkdiag(Rk, Ri);
    end

    if isempty(Yk)
        Xk = X_k;
        Pk = P_k;
        return;
    end

    % Correccion
    Sk = Hk * P_k * Hk' + Rk;
    Wk = (P_k * Hk') / Sk;

    Xk = X_k + Wk * Yk;

    Pk = (eye(3) - Wk * Hk) * P_k;
    Pk = 0.5 * (Pk + Pk');
end
