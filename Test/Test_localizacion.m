clear; clc; close all;
raizProyecto = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(raizProyecto));
load(fullfile(raizProyecto, 'parametros_calibracion.mat'));
%% 1. MAPA DE 10 BALIZAS DEL ENTORNO MapaMuseo.xml [id, x, y]
balizas_mapa = construirMapaBalizas();

%% 3. INICIALIZACIÓN DEL ROBOT Y DEL FILTRO EN SALA 1
pose_ini = [1.8, 1.5, 0.0];
apoloPlaceMRobot('Marvin', [pose_ini(1), pose_ini(2), 0], pose_ini(3));
apoloResetOdometry('Marvin', [0, 0, 0]);
apoloUpdate();

% Estado estimado inicial
Xk = [2.1; 1.2; 0.15];
Pk = diag([0.1, 0.1, 0.05]);

%% 4. SECUENCIA DE TELE-OPERACIÓN POR EL MUSEO 3x3 [v, w, pasos]
dt = 0.1;
w90 = (pi/2) / 3.0;

comandos = [
    0.40,  0.00, 110;   % Sala 1: avanzar al Este hasta X = 6.2 m
    0.00,  w90,   30;   % Girar 90º Norte
    0.40,  0.00,  62;   % Subir hasta Y = 3.98 m (centro puerta Este)
    0.00, -w90,   30;   % Girar 90º Este
    0.45,  0.00, 345;   % Cruzar Sala 1 -> Sala 2 -> entrada Sala 3 (X = 21.7 m)
    0.00,  w90,   30;   % Girar 90º Norte en Sala 3
    0.40,  0.00,  50;   % Subir hasta Y = 5.98 m (rodeando mesa Sala 3)
    0.00, -w90,   30;   % Girar 90º Este
    0.40,  0.00,  57;   % Avanzar hasta X = 24.0 m (alineado con puerta Norte)
    0.00,  w90,   30;   % Girar 90º Norte
    0.40,  0.00, 125;   % Entrar a Sala 6 hasta Y = 11.0 m
    0.00,  w90,   30;   % Girar 90º Oeste
    0.40,  0.00,  50;   % Desplazarse a X = 22.0 m (pasillo izq. de Sala 6)
    0.00, -w90,   30;   % Girar 90º Norte
    0.40,  0.00, 145;   % Subir por Sala 6 hasta Y = 16.8 m
    0.00, -w90,   30;   % Girar 90º Este
    0.40,  0.00,  50;   % Volver a X = 24.0 m (puerta Norte Sala 6)
    0.00,  w90,   30;   % Girar 90º Norte
    0.40,  0.00, 110;   % Cruzar pasillo y entrar a Sala 9 (Y = 21.2 m)
    0.00, -w90,   30;   % Girar 90º Este
    0.40,  0.00,  55;   % Avanzar hasta X = 26.2 m (pasillo derecho Sala 9)
    0.00,  w90,   30;   % Girar 90º Norte
    0.40,  0.00, 125    % Subir hasta esquina NE de Sala 9 (26.2, 26.2)
];

hist_real = []; hist_odo = []; hist_ekf = []; hist_P = []; hist_nLM = [];
odo_prev = apoloGetOdometry('Marvin');
pose_odo_global = pose_ini(:);
colision = false;

%% 5. BUCLE PRINCIPAL DE SIMULACIÓN Y EKF
for tramo = 1:size(comandos, 1)
    if colision
        break; 
    end

    v_cmd = comandos(tramo, 1);
    w_cmd = comandos(tramo, 2);
    n_pasos = comandos(tramo, 3);
    
    for k = 1:n_pasos
        ok = apoloMoveMRobot('Marvin', [v_cmd, w_cmd], dt);
        if ~ok
            warning('Colisión detectada en tramo %d, paso %d', tramo, k);
            colision = true;
            break;
        end
        apoloUpdate();
        pause(0.01); % Ajusta la velocidad visual
        
        % Odometría y actualización EKF usando la función común EKF.m
        odo_curr = apoloGetOdometry('Marvin');

        dx_o = odo_curr(1) - odo_prev(1);
        dy_o = odo_curr(2) - odo_prev(2);
        dth  = normalizarAngulo(odo_curr(3) - odo_prev(3));
        dd   = hypot(dx_o, dy_o);
        if (dx_o*cos(odo_prev(3)) + dy_o*sin(odo_prev(3))) < 0
            dd = -dd;
        end

        pose_odo_global = [
            pose_odo_global(1) + dd * cos(pose_odo_global(3) + dth/2);
            pose_odo_global(2) + dd * sin(pose_odo_global(3) + dth/2);
            normalizarAngulo(pose_odo_global(3) + dth)
        ];

        lm = apoloGetLaserLandMarks('LMS100');
        m = length(lm.id);

        [Xk, Pk, odo_prev] = EKF(Xk, Pk, odo_prev, odo_curr, ...
            lm, balizas_mapa, alpha_d, alpha_th, R_dist, R_ang);
        
        p_real = apoloGetLocationMRobot('Marvin');
        hist_real(:, end+1) = [p_real(1); p_real(2); p_real(4)];
        hist_odo(:, end+1)  = pose_odo_global;
        hist_ekf(:, end+1)  = Xk;
        hist_P(:, end+1)    = diag(Pk);
        hist_nLM(end+1)     = m;
    end
end

%% 6. GRÁFICAS DE RESULTADOS
err_ekf = hist_real - hist_ekf;
err_odo = hist_real - hist_odo;

fprintf('Error RMS Posición Odometría Pura: %.4f m\n', sqrt(mean(err_odo(1,:).^2 + err_odo(2,:).^2)));
fprintf('Error RMS Posición Filtro EKF:     %.4f m\n', sqrt(mean(err_ekf(1,:).^2 + err_ekf(2,:).^2)));

figure('Name', 'Museo 3x3: Real vs Odometria vs EKF');
plot(hist_real(1,:), hist_real(2,:), 'g-', 'LineWidth', 1.8); hold on;
plot(hist_odo(1,:),  hist_odo(2,:),  'r--', 'LineWidth', 1.2);
plot(hist_ekf(1,:),  hist_ekf(2,:),  'b-', 'LineWidth', 1.4);
plot(balizas_mapa(:,2), balizas_mapa(:,3), 'gs', 'MarkerFaceColor', 'g', 'MarkerSize', 6);
legend('Trayectoria Real', 'Odometría Pura', 'Estimación EKF', 'Balizas (10)', 'Location', 'northwest');
xlabel('X (m)'); ylabel('Y (m)'); title('Localización EKF en el Museo 3x3');
axis equal; xlim([0 28]); ylim([0 28]); grid on;