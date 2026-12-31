
clear;
clc;
close all;

%% Calibracion de odometria y LiDAR LMS100 en Apolo (MapaMuseo.xml)

raizProyecto = fileparts(mfilename('fullpath'));
addpath(genpath(raizProyecto));

N_odo = 100;
N_sens = 200;
dt = 0.1;

pos_lineal = [2.0, 6.0, 0];
pos_angular = [2.0, 6.0, 0];
pos_sensores = [9.0, 6.0, 0];
theta_sensores = pi/2;
id_objetivo = 10; % LM10 en (9,9)

%% Calibracion de odometria lineal
n_pasos_nivel = [16 31 62]; % ~0.52 m, ~1.02 m, ~2.02 m
nL = numel(n_pasos_nivel);

err_d = nan(N_odo, nL);
d_real_total = nan(N_odo, nL);

n_col_lin = 0;

for j = 1:nL

    n = n_pasos_nivel(j);

    % Primera mitad a 0.25 m/s
    % Segunda mitad a 0.40 m/s

    v_pasos = [ ...
        0.25 * ones(1, floor(n/2)), ...
        0.40 * ones(1, n-floor(n/2))];

    fprintf('\nCalibracion lineal: %d pasos\n', n);

    for k = 1:N_odo

        % Colocar robot y resetear odometria
        apoloPlaceMRobot('Marvin', pos_lineal, 0);
        apoloResetOdometry('Marvin', [0 0 0]);
        apoloUpdate();

        p_ini = apoloGetLocationMRobot('Marvin');

        colision = false;

        % Ejecutar movimiento paso a paso
        for i = 1:numel(v_pasos)

            ok = apoloMoveMRobot( ...
                'Marvin', [v_pasos(i), 0], dt);

            if ~ok
                colision = true;
                break;
            end

            apoloUpdate();

        end

        if colision
            n_col_lin = n_col_lin + 1;
            continue;
        end

        % Posicion final real y odometrica
        p_fin = apoloGetLocationMRobot('Marvin');
        odo = apoloGetOdometry('Marvin');

        d_real = hypot( ...
            p_fin(1)-p_ini(1), ...
            p_fin(2)-p_ini(2));

        d_odo = hypot(odo(1), odo(2));

        d_real_total(k,j) = d_real;
        err_d(k,j) = d_odo - d_real;

    end
end

%% 3. CALCULO DE ALPHA_D

d_medio = nan(nL,1);
var_d = nan(nL,1);
n_validos_lin = zeros(nL,1);

for j = 1:nL

    ok = isfinite(err_d(:,j)) & ...
         isfinite(d_real_total(:,j));

    n_validos_lin(j) = sum(ok);

    if n_validos_lin(j) < 2
        error('Insuficientes movimientos validos en nivel %d.',j);
    end

    d_medio(j) = mean(d_real_total(ok,j));
    var_d(j) = var(err_d(ok,j));

end

% Ajuste por minimos cuadrados:
% Var(error lineal) = alpha_d * distancia

alpha_d = (d_medio' * var_d) / ...
          (d_medio' * d_medio);

%% Calibracion de odometria angular

err_th = nan(N_odo,1);
th_real_total = nan(N_odo,1);

n_col_ang = 0;

for k = 1:N_odo

    apoloPlaceMRobot('Marvin', pos_angular, 0);
    apoloResetOdometry('Marvin', [0 0 0]);
    apoloUpdate();

    p_ini = apoloGetLocationMRobot('Marvin');

    colision = false;

    % Giro de 20 pasos a 0.4 rad/s
    for i = 1:20

        ok = apoloMoveMRobot('Marvin', [0 0.4], dt);

        if ~ok
            colision = true;
            break;
        end

        apoloUpdate();

    end

    if colision
        n_col_ang = n_col_ang + 1;
        continue;
    end

    p_fin = apoloGetLocationMRobot('Marvin');
    odo = apoloGetOdometry('Marvin');

    % Giro real
    th_real = atan2( ...
        sin(p_fin(4)-p_ini(4)), ...
        cos(p_fin(4)-p_ini(4)));

    % Giro odometrico
    th_odo = odo(3);

    th_real_total(k) = abs(th_real);

    % Error angular normalizado
    err_th(k) = atan2( ...
        sin(th_odo-th_real), ...
        cos(th_odo-th_real));

end

% Solo muestras validas
ok_th = isfinite(err_th) & isfinite(th_real_total);

if sum(ok_th) < 2
    error('Insuficientes giros validos para calibrar.');
end

alpha_th = var(err_th(ok_th)) / ...
           mean(th_real_total(ok_th));

%% Calibracion del LiDAR LMS100 con LM10
apoloPlaceMRobot('Marvin', pos_sensores, theta_sensores);
apoloUpdate();
pause(1);

lm_inicial = apoloGetLaserLandMarks('LMS100');

fprintf('\nBalizas detectadas inicialmente:\n');
disp(lm_inicial.id);

if isempty(lm_inicial.id) || ...
        ~any(lm_inicial.id == id_objetivo)

    error(['LM10 no se detecta desde (9,6). ', ...
           'Comprueba la posicion del robot y su visibilidad en Apolo.']);

end

fprintf('LM10 detectada correctamente.\n');

% Reservar memoria para las medidas
lm_dist = nan(N_sens,1);
lm_ang = nan(N_sens,1);

laser_haz_central = nan(N_sens,1);

for k = 1:N_sens

    % Actualizar simulacion antes de cada lectura
    apoloUpdate();

    %% Medida de la baliza LM10

    lm = apoloGetLaserLandMarks('LMS100');

    idx = find(lm.id == id_objetivo, 1);

    if ~isempty(idx)

        lm_dist(k) = lm.distance(idx);
        lm_ang(k) = lm.angle(idx);

    end

    %% Medida del haz central del laser

    scan = apoloGetLaserData('LMS100');

    if ~isempty(scan)

        laser_haz_central(k) = ...
            scan(round(numel(scan)/2));

    end

end

%% Calculo de varianzas y guardado

% Filtrar medidas validas de LM10
valid_lm = isfinite(lm_dist) & ...
           isfinite(lm_ang) & ...
           lm_dist > 0;

dist_v = lm_dist(valid_lm);
ang_v = lm_ang(valid_lm);

if numel(dist_v) < 2
    error('No hay suficientes medidas validas de LM10.');
end

% Varianza de distancia
R_dist = var(dist_v);

% Varianza angular circular
media_ang = atan2( ...
    mean(sin(ang_v)), ...
    mean(cos(ang_v)));

err_ang = atan2( ...
    sin(ang_v-media_ang), ...
    cos(ang_v-media_ang));

R_ang = var(err_ang);

%% Filtrar medidas validas del laser

laser_valid = laser_haz_central( ...
    isfinite(laser_haz_central) & ...
    laser_haz_central > 0);

if numel(laser_valid) < 2

    warning('No hay suficientes medidas validas del laser.');
    R_laser = NaN;

else

    R_laser = var(laser_valid);

end

%% 7. GUARDAR PARAMETROS

save(fullfile(raizProyecto, 'parametros_calibracion.mat'), ...
    'alpha_d', 'alpha_th', ...
    'R_dist', 'R_ang', ...
    'R_laser');

%% 8. MOSTRAR RESULTADOS

fprintf('\n============================================\n');
fprintf('       RESULTADOS DE CALIBRACION\n');
fprintf('============================================\n');

fprintf('\nODOMETRIA:\n');
fprintf('Alpha_d:  %.6e m^2/m\n', alpha_d);
fprintf('Alpha_th: %.6e rad^2/rad\n', alpha_th);

fprintf('\nSENSORES (LIDAR LMS100):\n');
fprintf('R_dist:  %.6e m^2\n', R_dist);
fprintf('R_ang:   %.6e rad^2\n', R_ang);
fprintf('R_laser: %.6e m^2\n', R_laser);

fprintf('\nDISTANCIAS MEDIAS:\n');
disp(d_medio');

fprintf('VARIANZAS POR NIVEL:\n');
disp(var_d');

fprintf('INTENTOS VALIDOS POR NIVEL:\n');
disp(n_validos_lin');

fprintf('\nIntentos descartados por colision:\n');
fprintf('Lineal: %d\n', n_col_lin);
fprintf('Angular: %d\n', n_col_ang);

fprintf('\nMuestras validas de LM10: %d de %d\n', ...
    numel(dist_v), N_sens);

fprintf('Muestras validas laser: %d de %d\n', ...
    numel(laser_valid), N_sens);

fprintf('\nParametros guardados en parametros_calibracion.mat\n');

%% 9. GRAFICAS

figure('Name','Calibracion de odometria y LiDAR LMS100');

subplot(2,3,1);
histogram(err_d(:), 15);
title('Error odometria lineal');
xlabel('Error (m)');
ylabel('Frecuencia');
grid on;

subplot(2,3,2);
histogram(err_th(ok_th), 15);
title('Error odometria angular');
xlabel('Error (rad)');
ylabel('Frecuencia');
grid on;

subplot(2,3,3);
histogram(dist_v-mean(dist_v), 15);
title('Ruido distancia LM10');
xlabel('Desviacion (m)');
ylabel('Frecuencia');
grid on;

subplot(2,3,4);
histogram(err_ang, 15);
title('Ruido angular LM10');
xlabel('Desviacion (rad)');
ylabel('Frecuencia');
grid on;

subplot(2,3,5);
if ~isempty(laser_valid)
    histogram(laser_valid - mean(laser_valid), 15);
end
title('Ruido haz central LiDAR');
xlabel('Desviacion (m)');
ylabel('Frecuencia');
grid on;
