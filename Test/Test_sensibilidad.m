clear; clc; close all;
raizProyecto = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(raizProyecto));
load(fullfile(raizProyecto, 'parametros_calibracion.mat'));
%% 1. MAPA DE 10 BALIZAS Y PARÁMETROS CALIBRADOS BASE
balizas_mapa = construirMapaBalizas();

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
];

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
cfg_base.ids_ok = 1:10;              % Las 10 balizas reales del mapa

%% 3. EXPERIMENTO 1: INFLUENCIA DE LA COVARIANZA INICIAL P(0|0)
% Probamos con un error inicial grande: X0 = [3.0; 1.8; 0.4]
c1a = cfg_base; c1a.X0 = [2.6; 0.8; 0.4]; c1a.P0 = diag([1e-5, 1e-5, 1e-5]);
c1b = cfg_base; c1b.X0 = [2.6; 0.8; 0.4]; c1b.P0 = diag([0.5,  0.5,  0.2]);
c1c = cfg_base; c1c.X0 = [2.6; 0.8; 0.4]; c1c.P0 = diag([10.0, 10.0, 2.0]);

r1a = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c1a);
r1b = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c1b);
r1c = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c1c);

%% 4. EXPERIMENTO 2: INFLUENCIA DEL RUIDO DEL PROCESO Q(k)
c2a = cfg_base; c2a.esc_Q = 0.01; % Q subestimada (confía demasiado en odometría)
c2b = cfg_base; c2b.esc_Q = 1.0;  % Q calibrada
c2c = cfg_base; c2c.esc_Q = 100;  % Q sobreestimada (desconfía de odometría)

r2a = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c2a);
r2b = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c2b);
r2c = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c2c);

%% 5. EXPERIMENTO 3: INFLUENCIA DEL RUIDO DE MEDIDA R(k)
c3a = cfg_base; c3a.esc_R = 0.01; % R subestimada (confía ciegamente en láser)
c3b = cfg_base; c3b.esc_R = 1.0;  % R calibrada
c3c = cfg_base; c3c.esc_R = 100;  % R sobreestimada (ignora correcciones láser)

r3a = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c3a);
r3b = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c3b);
r3c = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c3c);

%% 6. EXPERIMENTO 4: MODELO DE OBSERVACIÓN Y DENSIDAD DE BALIZAS EN EL MAPA
c4a = cfg_base;                                                  % Modelo propuesto (Dist + Áng, 10 balizas)
c4b = cfg_base; c4b.modo = 'solo_ang';                           % Modelo ejemplo kalman.m (Solo Ángulo)
c4c = cfg_base; c4c.ids_ok = [1, 3, 5, 7];                       % Mapa disperso (4 balizas reales en esquinas)

r4a = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c4a);
r4b = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c4b);
r4c = ejecutar_ekf(datos, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang, c4c);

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
imprimir_fila('Exp 4A: Modelo Dist+Ang (10 balizas)',   r4a);
imprimir_fila('Exp 4B: Modelo Solo Angulo (kalman.m)',  r4b);
imprimir_fila('Exp 4C: Mapa disperso (4 balizas)',      r4c);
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
legend('Propuesto (Dist+Áng, 10 balizas)', 'Ejemplo (Solo Ángulo)', 'Mapa disperso (4 balizas)'); grid on;

subplot(2,1,2);
semilogy(r4a.traza_P, 'b-'); hold on;
semilogy(r4b.traza_P, 'r--');
semilogy(r4c.traza_P, 'g-');
ylabel('Traza P(k|k) [log]'); xlabel('Iteración (k)'); grid on;


function imprimir_fila(nombre, r)
    fprintf('%-43s |   %6.4f    |    %6.4f\n', nombre, r.rms_pos, r.rms_ang);
end