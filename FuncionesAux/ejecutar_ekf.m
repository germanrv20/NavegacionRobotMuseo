function res = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, cfg)
N = size(datos.odo, 2);
Lx = 0.1;
Xk = cfg.X0;
Pk = cfg.P0;
odo_prev = [0; 0; 0];

X_est   = zeros(3, N);
traza_P = zeros(1, N);

for k = 1:N
    odo_curr = datos.odo(:, k);
    dx_o = odo_curr(1) - odo_prev(1);
    dy_o = odo_curr(2) - odo_prev(2);
    dth  = atan2(sin(odo_curr(3) - odo_prev(3)), cos(odo_curr(3) - odo_prev(3)));
    dd   = hypot(dx_o, dy_o);
    if (dx_o*cos(odo_prev(3)) + dy_o*sin(odo_prev(3))) < 0, dd = -dd; end
    odo_prev = odo_curr;

    % Predicción
    ang_mid = Xk(3) + dth/2;
    X_pred = [
        Xk(1) + dd * cos(ang_mid);
        Xk(2) + dd * sin(ang_mid);
        atan2(sin(Xk(3) + dth), cos(Xk(3) + dth))
        ];
    Phi = [1, 0, -dd*sin(ang_mid); 0, 1, dd*cos(ang_mid); 0, 0, 1];
    B   = [cos(ang_mid), -0.5*dd*sin(ang_mid); sin(ang_mid), 0.5*dd*cos(ang_mid); 0, 1];
    Qk  = cfg.esc_Q * diag([alpha_d * abs(dd) + 1e-9, alpha_th * abs(dth) + 1e-9]);
    P_pred = Phi * Pk * Phi' + B * Qk * B';

    % Corrección
    lm = datos.lm{k};
    xL = X_pred(1) + Lx * cos(X_pred(3));
    yL = X_pred(2) + Lx * sin(X_pred(3));

    Z_real = []; Z_est = []; H = []; R_list = {};
    for i = 1:length(lm.id)
        id_b = lm.id(i);
        if ~ismember(id_b, cfg.ids_ok), continue; end
        idx_m = find(balizas_mapa(:,1) == id_b, 1);
        if isempty(idx_m), continue; end

        xb = balizas_mapa(idx_m, 2);
        yb = balizas_mapa(idx_m, 3);
        dx = xb - xL; dy = yb - yL;
        q = dx^2 + dy^2; d_est = sqrt(q);
        if d_est < 1e-6, continue; end
        ang_est = atan2(dy, dx) - X_pred(3);

        if strcmp(cfg.modo, 'dist_ang')
            Z_real = [Z_real; lm.distance(i); lm.angle(i)];
            Z_est  = [Z_est;  d_est;          ang_est];
            H = [H;
                -dx/d_est, -dy/d_est, (Lx*(dx*sin(X_pred(3)) - dy*cos(X_pred(3))))/d_est;
                dy/q,     -dx/q,     -1 - (Lx*(dx*cos(X_pred(3)) + dy*sin(X_pred(3))))/q];
            R_list{end+1} = cfg.esc_R * diag([R_dist, R_ang]);
        else % 'solo_ang' (modelo ejemplo kalman.m)
            Z_real = [Z_real; lm.angle(i)];
            Z_est  = [Z_est;  ang_est];
            H = [H; dy/q, -dx/q, -1 - (Lx*(dx*cos(X_pred(3)) + dy*sin(X_pred(3))))/q];
            R_list{end+1} = cfg.esc_R * R_ang;
        end
    end

    if ~isempty(Z_real)
        Rk = blkdiag(R_list{:});
        Yk = Z_real - Z_est;
        if strcmp(cfg.modo, 'dist_ang')
            for j = 2:2:length(Yk), Yk(j) = atan2(sin(Yk(j)), cos(Yk(j))); end
        else
            for j = 1:length(Yk),   Yk(j) = atan2(sin(Yk(j)), cos(Yk(j))); end
        end
        Sk = H * P_pred * H' + Rk;
        Wk = P_pred * H' / Sk;
        Xk = X_pred + Wk * Yk;
        Xk(3) = atan2(sin(Xk(3)), cos(Xk(3)));
        I_WH = eye(3) - Wk * H;
        Pk = I_WH * P_pred * I_WH' + Wk * Rk * Wk';
        Pk = 0.5 * (Pk + Pk');
    else
        Xk = X_pred;
        Pk = P_pred;
    end

    X_est(:, k) = Xk;
    traza_P(k)  = trace(Pk);
end

err = datos.real - X_est;
err(3,:) = atan2(sin(err(3,:)), cos(err(3,:)));
res.err_pos = hypot(err(1,:), err(2,:));
res.traza_P = traza_P;
res.rms_pos = sqrt(mean(res.err_pos.^2));
res.rms_ang = sqrt(mean(err(3,:).^2));
end
