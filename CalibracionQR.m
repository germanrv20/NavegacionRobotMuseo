clear; clc; close all;

N_odo = 200;      % Número de repeticiones para odometría
N_sens = 500;    % Número de muestras estáticas para sensores
dt = 0.1;        % Paso de tiempo (s)

%% 1. CALIBRACIÓN DE ODOMETRÍA LINEAL (Avance recto)
err_d = zeros(N_odo, 1);
d_real_total = zeros(N_odo, 1);

for k = 1:N_odo
    apoloPlaceMRobot('Marvin', [2, 2.5, 0], 0);
    apoloResetOdometry('Marvin', [0, 0, 0]);
    apoloUpdate();
    
    p_ini = apoloGetLocationMRobot('Marvin'); % [x, y, z, rz]
    
    % Avanzar 20 pasos a v = 0.25 m/s (~0.5 m)
    for i = 1:20
        apoloMoveMRobot('Marvin', [0.25, 0.0], dt);
    end
    apoloUpdate();
    
    p_fin = apoloGetLocationMRobot('Marvin');
    odo = apoloGetOdometry('Marvin'); % [x, y, theta]
    
    d_real = hypot(p_fin(1) - p_ini(1), p_fin(2) - p_ini(2));
    d_odo  = hypot(odo(1), odo(2));
    
    d_real_total(k) = d_real;
    err_d(k) = d_odo - d_real;
end

% Varianza del error lineal por metro recorrido (para escalar con |Delta_d|)
var_d_por_metro = var(err_d) / mean(d_real_total);

%% 2. CALIBRACIÓN DE ODOMETRÍA ANGULAR (Giro sobre sí mismo)
err_th = zeros(N_odo, 1);
th_real_total = zeros(N_odo, 1);

for k = 1:N_odo
    apoloPlaceMRobot('Marvin', [3.5, 2.5, 0], 0);
    apoloResetOdometry('Marvin', [0, 0, 0]);
    apoloUpdate();
    
    p_ini = apoloGetLocationMRobot('Marvin');
    
    % Girar 20 pasos a w = 0.4 rad/s (~0.8 rad)
    for i = 1:20
        apoloMoveMRobot('Marvin', [0.0, 0.4], dt);
    end
    apoloUpdate();
    
    p_fin = apoloGetLocationMRobot('Marvin');
    odo = apoloGetOdometry('Marvin');
    
    th_real = atan2(sin(p_fin(4) - p_ini(4)), cos(p_fin(4) - p_ini(4)));
    th_odo  = odo(3);
    
    th_real_total(k) = abs(th_real);
    err_th(k) = atan2(sin(th_odo - th_real), cos(th_odo - th_real));
end

% Varianza del error angular por radián girado (para escalar con |Delta_theta|)
var_th_por_rad = var(err_th) / mean(th_real_total);

%% 3. CALIBRACIÓN DE SENSORES (Robot estático viendo LM1 y pared)
apoloPlaceMRobot('Marvin', [3.0, 3.0, 0], pi/2);
apoloUpdate();

lm_dist = zeros(N_sens, 1);
lm_ang  = zeros(N_sens, 1);
laser_haz_central = zeros(N_sens, 1);
us_frontal = zeros(N_sens, 1);

for k = 1:N_sens
    lm = apoloGetLaserLandMarks('LMS100');
    idx = find(lm.id == 1, 1);
    if ~isempty(idx)
        lm_dist(k) = lm.distance(idx);
        lm_ang(k)  = lm.angle(idx);
    end
    
    scan = apoloGetLaserData('LMS100');
    laser_haz_central(k) = scan(round(end/2));
    
    us = apoloGetAllultrasonicSensors('Marvin');
    us_frontal(k) = us(1);
end

% Guardar parametros para ser utilizados
alpha_d = var_d_por_metro;
alpha_th = var_th_por_rad;
valid = lm_dist > 0;% Eliminar muestras no válidas antes de guardar las varianzas
dist_v = lm_dist(valid);
ang_v  = lm_ang(valid);
R_dist = var(dist_v);
R_ang = var(ang_v);
R_laser = var(laser_haz_central);
R_us = var(us_frontal);


save('parametros_calibracion.mat','alpha_d', 'alpha_th', 'R_dist', 'R_ang');

%% 4. RESULTADOS Y GRÁFICAS PARA LA MEMORIA
fprintf('=== RESULTADOS DE CALIBRACIÓN ===\n');
fprintf('Varianza odométrica lineal (alpha_d):   %.6e m^2/m\n', var_d_por_metro);
fprintf('Varianza odométrica angular (alpha_th): %.6e rad^2/rad\n', var_th_por_rad);
fprintf('Varianza distancia baliza (R_dist):     %.6e m^2\n', var(dist_v));
fprintf('Varianza ángulo baliza (R_ang):         %.6e rad^2\n', var(ang_v));
fprintf('Varianza láser nube puntos (R_laser):   %.6e m^2\n', var(laser_haz_central));
fprintf('Varianza ultrasonido frontal (R_us):    %.6e m^2\n', var(us_frontal));

figure('Name', 'Calibracion de Incertidumbre Q y R');
subplot(2,2,1); histogram(err_d, 12); title('Error Odometría Lineal (m)'); grid on;
subplot(2,2,2); histogram(err_th, 12); title('Error Odometría Angular (rad)'); grid on;
subplot(2,2,3); histogram(lm_dist - mean(lm_dist), 15); title('Ruido Distancia Baliza (m)'); grid on;
subplot(2,2,4); histogram(lm_ang - mean(lm_ang), 15); title('Ruido Ángulo Baliza (rad)'); grid on;