
function [Xk, Pk, odo_prev] = EKF(Xk, Pk, odo_prev, odo_curr, ...
    lm, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang)

Lx = 0.1;

%% Incrementos de odometria
dx_o = odo_curr(1) - odo_prev(1);
dy_o = odo_curr(2) - odo_prev(2);
dth = normalizarAngulo(odo_curr(3) - odo_prev(3));

dd = hypot(dx_o, dy_o);

if (dx_o*cos(odo_prev(3)) + dy_o*sin(odo_prev(3))) < 0
    dd = -dd;
end

odo_prev = odo_curr;

%% Prediccion
ang_mid = Xk(3) + dth/2;

X_pred = [
    Xk(1) + dd*cos(ang_mid);
    Xk(2) + dd*sin(ang_mid);
    normalizarAngulo(Xk(3) + dth)
];

Phi = [
    1, 0, -dd*sin(ang_mid);
    0, 1,  dd*cos(ang_mid);
    0, 0,  1
];

B = [
    cos(ang_mid), -0.5*dd*sin(ang_mid);
    sin(ang_mid),  0.5*dd*cos(ang_mid);
    0,             1
];

% Ruido del movimiento
Qk = diag([
    alpha_d*abs(dd) + 1e-9;
    alpha_th*abs(dth) + 1e-9
]);

P_pred = Phi*Pk*Phi' + B*Qk*B';

%% Correccion
xL = X_pred(1) + Lx*cos(X_pred(3));
yL = X_pred(2) + Lx*sin(X_pred(3));

Z_real = [];
Z_est = [];
H = [];
R_list = {};

if isstruct(lm) && isfield(lm, 'id')
    numBalizas = length(lm.id);
else
    numBalizas = 0;
end

for i = 1:numBalizas

    id_b = lm.id(i);

    % Buscar la baliza en el mapa
    idx_m = find(balizas_mapa(:,1) == id_b, 1);

    if isempty(idx_m)
        continue;
    end

    xb = balizas_mapa(idx_m,2);
    yb = balizas_mapa(idx_m,3);

    dx = xb - xL;
    dy = yb - yL;

    q = dx^2 + dy^2;
    d_est = sqrt(q);

    if d_est < 1e-6
        continue;
    end

    ang_est = normalizarAngulo(atan2(dy,dx) - X_pred(3));

    % Observaciones reales y estimadas
    Z_real = [Z_real;
              lm.distance(i);
              lm.angle(i)];

    Z_est = [Z_est;
             d_est;
             ang_est];

    % Jacobiano de observacion
    H = [H;
        -dx/d_est, -dy/d_est, ...
        (Lx*(dx*sin(X_pred(3))-dy*cos(X_pred(3))))/d_est;

         dy/q, -dx/q, ...
        -1-(Lx*(dx*cos(X_pred(3))+dy*sin(X_pred(3)))/q)];

    % Covarianza del ruido de medida
    R_list{end+1} = diag([R_dist, R_ang]);

end

%% Actualizacion del EKF
if ~isempty(Z_real)

    Rk = blkdiag(R_list{:});

    Yk = Z_real - Z_est;

    % Normalizar diferencias angulares
    for j = 2:2:length(Yk)
        Yk(j) = normalizarAngulo(Yk(j));
    end

    Sk = H*P_pred*H' + Rk;

    Wk = P_pred*H'/Sk;

    Xk = X_pred + Wk*Yk;
    Xk(3) = normalizarAngulo(Xk(3));

    I_WH = eye(3) - Wk*H;
    Pk = I_WH*P_pred*I_WH' + Wk*Rk*Wk';
    Pk = 0.5*(Pk + Pk');

else

    % Si no se detectan balizas, solo se realiza la prediccion
    Xk = X_pred;
    Pk = P_pred;

end

end
