clear; clc; close all;

%% 1. MAPA DE 24 BALIZAS Y PARÁMETROS CALIBRADOS BASE
balizas_mapa = [
     1,  7.7,  1.0;   % Sala 1
     2, 14.0,  7.7;   % Sala 2
     3, 20.3,  7.7;   % Sala 3
     4, 21.0, 17.7;   % Sala 6
     5, 20.3, 26.9;   % Sala 9
     6, 10.3, 26.9;   % Sala 8
     7,  7.7, 20.3;   % Sala 7
     8,  7.7, 17.7;   % Sala 4
     9, 17.7, 17.7;   % Sala 5
    10,  9.0,  9.0    % Cruce Pasillos SO (regreso)
];
alpha_d_cal =  4.008356e-05; % m^2/m
alpha_th_cal = 1.628526e-05; % rad^2/rad
R_dist_cal   = 1.459872e-04; % m^2
R_ang_cal    = 3.945766e-04; % rad^2

%% 2. ADQUISICIÓN DEL RECORRIDO REAL EN EL MUSEO 3x3
fprintf('Recogiendo datos del recorrido en Apolo...\n');
pose_ini = [1.8, 1.5, 0.0];
apoloPlaceMRobot('Marvin', [pose_ini(1), pose_ini(2), 0], pose_ini(3));
apoloResetOdometry('Marvin', [0, 0, 0]);
apoloUpdate();

dt = 0.1;
w90 = (pi/2) / 3.0;
comandos = [
    0.40,  0.00, 110;   0.00,  w90,   30;   0.40,  0.00,  62;   0.00, -w90,   30;
    0.45,  0.00, 345;   0.00,  w90,   30;   0.40,  0.00,  50;   0.00, -w90,   30;
    0.40,  0.00,  57;   0.00,  w90,   30;   0.40,  0.00, 125;   0.00,  w90,   30;
    0.40,  0.00,  50;   0.00, -w90,   30;   0.40,  0.00, 145;   0.00, -w90,   30;
    0.40,  0.00,  50;   0.00,  w90,   30;   0.40,  0.00, 110;   0.00, -w90,   30;
    0.40,  0.00,  55;   0.00,  w90,   30;   0.40,  0.00, 125
];;

N_total = sum(comandos(:,3));
datos.odo  = zeros(3, N_total);
datos.real = zeros(3, N_total);
datos.lm   = cell(1, N_total);

idx = 0;
for tramo = 1:size(comandos, 1)
    for k = 1:comandos(tramo, 3)
        idx = idx + 1;
        apoloMoveMRobot('Marvin', [comandos(tramo,1), comandos(tramo,2)], dt);
        apoloUpdate();
        
        datos.odo(:, idx)  = apoloGetOdometry('Marvin')';
        p_r = apoloGetLocationMRobot('Marvin');
        datos.real(:, idx) = [p_r(1); p_r(2); p_r(4)];
        datos.lm{idx}      = apoloGetLaserLandMarks('LMS100');
    end
end
fprintf('Recorrido completado (%d muestras). Ejecutando experimentos EKF...\n\n', N_total);

% Configuración base nominal
cfg_base.X0     = [2.2; 1.1; 0.25];          % Error inicial deliberado (+0.4m, -0.4m, +14º)
cfg_base.P0     = diag([0.2, 0.2, 0.1]);
cfg_base.esc_Q  = 1.0;
cfg_base.esc_R  = 1.0;
cfg_base.modo   = 'dist_ang';
cfg_base.ids_ok = 1:24;              % Balizas activas en el mapa

%% 3. EXPERIMENTO 1: INFLUENCIA DE LA COVARIANZA INICIAL P(0|0)
% Probamos con un error inicial grande: X0 = [3.0; 1.8; 0.4]
c1a = cfg_base; c1a.X0 = [2.6; 0.8; 0.4]; c1a.P0 = diag([1e-5, 1e-5, 1e-5]);
c1b = cfg_base; c1b.X0 = [2.6; 0.8; 0.4]; c1b.P0 = diag([0.5,  0.5,  0.2]);
c1c = cfg_base; c1c.X0 = [2.6; 0.8; 0.4]; c1c.P0 = diag([10.0, 10.0, 2.0]);

r1a = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c1a);
r1b = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c1b);
r1c = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c1c);

%% 4. EXPERIMENTO 2: INFLUENCIA DEL RUIDO DEL PROCESO Q(k)
c2a = cfg_base; c2a.esc_Q = 0.01; % Q subestimada (confía demasiado en odometría)
c2b = cfg_base; c2b.esc_Q = 1.0;  % Q calibrada
c2c = cfg_base; c2c.esc_Q = 100;  % Q sobreestimada (desconfía de odometría)

r2a = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c2a);
r2b = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c2b);
r2c = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c2c);

%% 5. EXPERIMENTO 3: INFLUENCIA DEL RUIDO DE MEDIDA R(k)
c3a = cfg_base; c3a.esc_R = 0.01; % R subestimada (confía ciegamente en láser)
c3b = cfg_base; c3b.esc_R = 1.0;  % R calibrada
c3c = cfg_base; c3c.esc_R = 100;  % R sobreestimada (ignora correcciones láser)

r3a = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c3a);
r3b = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c3b);
r3c = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c3c);

%% 6. EXPERIMENTO 4: MODELO DE OBSERVACIÓN Y DENSIDAD DE BALIZAS EN EL MAPA
c4a = cfg_base;                                                  % Modelo propuesto (Dist + Áng, 11 balizas)
c4b = cfg_base; c4b.modo = 'solo_ang';                           % Modelo ejemplo kalman.m (Solo Ángulo)
c4c = cfg_base; c4c.ids_ok = [1, 2, 6, 15, 20, 21];              % Mapa pobre (sin balizas en Sala 2 ni Pasillo)

r4a = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c4a);
r4b = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c4b);
r4c = ejecutar_ekf(datos, balizas_mapa, alpha_d_cal, alpha_th_cal, R_dist_cal, R_ang_cal, c4c);

%% 7. TABLA RESUMEN DE ERRORES RMS EN CONSOLA
fprintf('=========================================================================\n');
fprintf('EXPERIMENTO / CONFIGURACIÓN                 | RMS Pos (m) | RMS Ang (rad)\n');
fprintf('-------------------------------------------------------------------------\n');
imprimir_fila('Exp 1A: P0 muy pequeña (1e-5)',          r1a);
imprimir_fila('Exp 1B: P0 equilibrada (0.5)',           r1b);
imprimir_fila('Exp 1C: P0 muy grande (10.0)',           r1c);
fprintf('-------------------------------------------------------------------------\n');
imprimir_fila('Exp 2A: Q subestimada (0.01 * Q_cal)',   r2a);
imprimir_fila('Exp 2B: Q calibrada   (1.00 * Q_cal)',   r2b);
imprimir_fila('Exp 2C: Q sobreestimada (100 * Q_cal)',  r2c);
fprintf('-------------------------------------------------------------------------\n');
imprimir_fila('Exp 3A: R subestimada (0.01 * R_cal)',   r3a);
imprimir_fila('Exp 3B: R calibrada   (1.00 * R_cal)',   r3b);
imprimir_fila('Exp 3C: R sobreestimada (100 * R_cal)',  r3c);
fprintf('-------------------------------------------------------------------------\n');
imprimir_fila('Exp 4A: Modelo Dist+Ang (11 balizas)',   r4a);
imprimir_fila('Exp 4B: Modelo Solo Angulo (kalman.m)',  r4b);
imprimir_fila('Exp 4C: Mapa disperso (solo 4 balizas)', r4c);
fprintf('=========================================================================\n');

%% 8. GENERACIÓN DE LAS 4 FIGURAS PARA LA MEMORIA
% Figura 1: Sensibilidad a P(0|0) (Primeras 200 muestras para ver convergencia)
figure('Name', 'Exp 1: Influencia de P(0|0)');
subplot(2,1,1);
plot(1:200, r1a.err_pos(1:200), 'r-', 'LineWidth', 1.3); hold on;
plot(1:200, r1b.err_pos(1:200), 'b-', 'LineWidth', 1.5);
plot(1:200, r1c.err_pos(1:200), 'g--', 'LineWidth', 1.3);
ylabel('Error Posición (m)'); title('Influencia de P(0|0) en la Convergencia Inicial');
legend('P0 = 10^{-5} (Rígida)', 'P0 = 0.5 (Equilibrada)', 'P0 = 10 (Muy abierta)'); grid on;

subplot(2,1,2);
semilogy(1:200, r1a.traza_P(1:200), 'r-', 'LineWidth', 1.3); hold on;
semilogy(1:200, r1b.traza_P(1:200), 'b-', 'LineWidth', 1.5);
semilogy(1:200, r1c.traza_P(1:200), 'g--', 'LineWidth', 1.3);
ylabel('Traza P(k|k) [log]'); xlabel('Iteración (k)'); grid on;

% Figura 2: Sensibilidad a Q(k)
figure('Name', 'Exp 2: Influencia de Q(k)');
subplot(2,1,1);
plot(r2a.err_pos, 'r-', 'LineWidth', 1.2); hold on;
plot(r2b.err_pos, 'b-', 'LineWidth', 1.4);
plot(r2c.err_pos, 'm-', 'LineWidth', 1.0);
ylabel('Error Posición (m)'); title('Influencia de la Matriz de Proceso Q(k)');
legend('0.01 \cdot Q_{cal}', 'Q_{cal} (Calibrada)', '100 \cdot Q_{cal}'); grid on;

subplot(2,1,2);
semilogy(r2a.traza_P, 'r-'); hold on;
semilogy(r2b.traza_P, 'b-');
semilogy(r2c.traza_P, 'm-');
ylabel('Traza P(k|k) [log]'); xlabel('Iteración (k)'); grid on;

% Figura 3: Sensibilidad a R(k)
figure('Name', 'Exp 3: Influencia de R(k)');
subplot(2,1,1);
plot(r3a.err_pos, 'r-', 'LineWidth', 1.0); hold on;
plot(r3b.err_pos, 'b-', 'LineWidth', 1.4);
plot(r3c.err_pos, 'k--', 'LineWidth', 1.3);
ylabel('Error Posición (m)'); title('Influencia de la Matriz de Observación R(k)');
legend('0.01 \cdot R_{cal}', 'R_{cal} (Calibrada)', '100 \cdot R_{cal}'); grid on;

subplot(2,1,2);
semilogy(r3a.traza_P, 'r-'); hold on;
semilogy(r3b.traza_P, 'b-');
semilogy(r3c.traza_P, 'k--');
ylabel('Traza P(k|k) [log]'); xlabel('Iteración (k)'); grid on;

% Figura 4: Modelo de observación y densidad de balizas en el mapa
figure('Name', 'Exp 4: Modelo de Observacion y Mapa');
subplot(2,1,1);
plot(r4a.err_pos, 'b-', 'LineWidth', 1.4); hold on;
plot(r4b.err_pos, 'r--', 'LineWidth', 1.2);
plot(r4c.err_pos, 'g-', 'LineWidth', 1.2);
ylabel('Error Posición (m)'); title('Comparación del Modelo de Observación y Mapa de Balizas');
legend('Propuesto (Dist+Áng, 11 balizas)', 'Ejemplo (Solo Ángulo)', 'Mapa disperso (4 balizas)'); grid on;

subplot(2,1,2);
semilogy(r4a.traza_P, 'b-'); hold on;
semilogy(r4b.traza_P, 'r--');
semilogy(r4c.traza_P, 'g-');
ylabel('Traza P(k|k) [log]'); xlabel('Iteración (k)'); grid on;

%% ==================== FUNCIONES LOCALES ====================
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
            Pk = (eye(3) - Wk * H) * P_pred;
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

function imprimir_fila(nombre, r)
    fprintf('%-43s |   %6.4f    |    %6.4f\n', nombre, r.rms_pos, r.rms_ang);
end