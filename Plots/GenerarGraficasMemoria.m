%% GenerarGraficasMemoria.m - Exporta las 12 figuras del proyecto en graficas/

clear;
clc;
close all;

raizProyecto = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(raizProyecto));

carpetaSalida = fullfile(raizProyecto, 'graficas');
if ~exist(carpetaSalida, 'dir')
    mkdir(carpetaSalida);
end

set(0, 'DefaultFigureVisible', 'off');
set(0, 'DefaultAxesFontSize', 10);

fprintf('============================================================\n');
fprintf('  GENERANDO GRAFICAS PARA LA MEMORIA EN: graficas/\n');
fprintf('============================================================\n');

%% Carga de mapa y parametros
mapa = LeerMapaApolo(fullfile(raizProyecto, 'MapaMuseo.xml'));
[ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa);
balizasMapa = construirMapaBalizas();
load(fullfile(raizProyecto, 'parametros_calibracion.mat'));

[puntosSalas, nombresSalas] = PuntosSalasMuseo();
xLim = [mapa.xMin, mapa.xMax];
yLim = [mapa.yMin, mapa.yMax];

%% 01. Mapa del entorno y balizas
fig1 = figure('Color', 'w', 'Position', [80, 80, 820, 760]);
imagesc(xLim, yLim, ocupacion);
set(gca, 'YDir', 'normal');
axis equal; axis tight; grid on;
colormap(gca, [0.97 0.97 0.98; 0.18 0.20 0.24]);
hold on;

posSalas = [
     4.0,  6.8;
    14.0,  4.0;
    24.0,  6.8;
     4.0, 17.0;
    14.0, 14.0;
    24.0, 17.0;
     4.0, 26.2;
    14.0, 23.8;
    24.0, 26.5
];
etiquetasSalas = {'Sala 1','Sala 2','Sala 3','Sala 4','Sala 5','Sala 6','Sala 7','Sala 8','Sala 9'};
for s = 1:9
    text(posSalas(s,1), posSalas(s,2), etiquetasSalas{s}, ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 10, ...
        'Color', [0.15 0.25 0.55], 'BackgroundColor', [1 1 1 0.78], 'Margin', 2);
end

hLM = plot(balizasMapa(:,2), balizasMapa(:,3), 'r^', ...
    'MarkerSize', 9, 'MarkerFaceColor', [0.95 0.2 0.15], 'LineWidth', 1.1);
for b = 1:size(balizasMapa, 1)
    text(balizasMapa(b,2) + 0.35, balizasMapa(b,3) + 0.35, ...
        sprintf('LM%d', balizasMapa(b,1)), 'FontSize', 8.5, ...
        'FontWeight', 'bold', 'Color', [0.75 0.05 0.05]);
end

hRob = plot(1.80, 1.50, 'ko', 'MarkerSize', 10, ...
    'MarkerFaceColor', [0.10 0.80 0.25], 'LineWidth', 1.3);
text(2.25, 1.30, 'Marvin (Inicio)', 'FontSize', 9, 'FontWeight', 'bold', 'Color', [0.05 0.45 0.1]);

xlabel('X (m)'); ylabel('Y (m)');
title('Entorno del Museo 3\times3 (28 m \times 28 m), 9 Salas y 10 Balizas Reflectantes');
legend([hRob, hLM], {'Posicion inicial Marvin [1.8, 1.5]', 'Balizas reflectantes (LM1-LM10)'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal');
hold off;
exportgraphics(fig1, fullfile(carpetaSalida, '01_mapa_museo_entorno.png'), 'Resolution', 220);
close(fig1);
fprintf('  [01/12] 01_mapa_museo_entorno.png\n');

%% 02. Ocupacion original vs inflada
fig2 = figure('Color', 'w', 'Position', [80, 100, 1180, 520]);
subplot(1, 2, 1);
imagesc(xLim, yLim, ocupacion);
set(gca, 'YDir', 'normal'); axis equal; axis tight; grid on;
colormap(gca, [1 1 1; 0.15 0.15 0.18]);
xlabel('X (m)'); ylabel('Y (m)');
title(sprintf('Mapa de Ocupacion Original (res = %.2f m, %.1f%% ocupado)', ...
    resolucion, 100*mean(ocupacion(:))));

subplot(1, 2, 2);
mapaComb = double(ocupacionInflada) + double(ocupacion);
imagesc(xLim, yLim, mapaComb);
set(gca, 'YDir', 'normal'); axis equal; axis tight; grid on;
colormap(gca, [1 1 1; 0.72 0.80 0.90; 0.15 0.15 0.18]);
xlabel('X (m)'); ylabel('Y (m)');
title(sprintf('Mapa Inflado C-Space (radio = 0.40 m, %.1f%% ocupado)', ...
    100*mean(ocupacionInflada(:))));
exportgraphics(fig2, fullfile(carpetaSalida, '02_mapa_ocupacion_inflado.png'), 'Resolution', 220);
close(fig2);
fprintf('  [02/12] 02_mapa_ocupacion_inflado.png\n');

%% 03-04. FM2 punto a punto y zoom comparativo
iniPP = [1.80, 1.50];
objPP = [26.00, 26.50];
[camA_pp, ~] = PlanificadorAStar(ocupacionInflada, iniPP, objPP, mapa, resolucion);

cfgPP = struct('distanciaSaturacion', 1.60, 'exponenteVelocidad', 1.50, ...
    'pasoGradiente', 0.35, 'paradaTemprana', false, 'verbose', false);
[camF_pp, infoF_pp] = PlanificadorFM2(ocupacionInflada, iniPP, objPP, mapa, resolucion, cfgPP);

fig3 = PlotFM2(mapa, ocupacion, iniPP, objPP, camF_pp, infoF_pp, camA_pp);
exportgraphics(fig3, fullfile(carpetaSalida, '03_fm2_fases_punto_a_punto.png'), 'Resolution', 220);
close(fig3);
fprintf('  [03/12] 03_fm2_fases_punto_a_punto.png\n');

fig4 = figure('Color', 'w', 'Position', [80, 100, 1180, 520]);
subplot(1, 2, 1);
imagesc(xLim, yLim, ocupacion); set(gca, 'YDir', 'normal'); axis equal; grid on;
colormap(gca, [1 1 1; 0.15 0.15 0.18]); hold on;
plot(camA_pp(:,1), camA_pp(:,2), 'b--', 'LineWidth', 2.2);
plot(camF_pp(:,1), camF_pp(:,2), 'r-',  'LineWidth', 2.5);
xlim([0 16]); ylim([0 12]);
xlabel('X (m)'); ylabel('Y (m)');
title('Zoom: Salas 1-2 y Puertas (FM^2 vs A*)');
legend('A*', 'FM^2', 'Location', 'northwest');

subplot(1, 2, 2);
imagesc(xLim, yLim, ocupacion); set(gca, 'YDir', 'normal'); axis equal; grid on;
colormap(gca, [1 1 1; 0.15 0.15 0.18]); hold on;
plot(camA_pp(:,1), camA_pp(:,2), 'b--', 'LineWidth', 2.2);
plot(camF_pp(:,1), camF_pp(:,2), 'r-',  'LineWidth', 2.5);
xlim([16 28]); ylim([14 28]);
xlabel('X (m)'); ylabel('Y (m)');
title('Zoom: Paso Estrecho (x=19 m) y Salas 6-9');
legend('A*', 'FM^2', 'Location', 'northwest');
exportgraphics(fig4, fullfile(carpetaSalida, '04_fm2_zoom_detalle.png'), 'Resolution', 220);
close(fig4);
fprintf('  [04/12] 04_fm2_zoom_detalle.png\n');

%% 05-06. Tour 9 salas y metricas comparativas
tA = tic;
camA_9 = zeros(0, 2);
for k = 1:size(puntosSalas, 1) - 1
    [trA, ~] = PlanificadorAStar(ocupacionInflada, puntosSalas(k,:), puntosSalas(k+1,:), mapa, resolucion);
    if isempty(camA_9), camA_9 = trA; else, camA_9 = [camA_9; trA(2:end,:)]; end %#ok<AGROW>
end
tiempoA9 = toc(tA);

cfgTour = struct('distanciaSaturacion', 1.60, 'exponenteVelocidad', 1.50, ...
    'pasoGradiente', 0.35, 'paradaTemprana', true, 'verbose', false);
[camF_9, infoF_9] = PlanificadorFM2(ocupacionInflada, puntosSalas(1,:), puntosSalas(2:end,:), mapa, resolucion, cfgTour);

fig5 = PlotFM2(mapa, ocupacion, puntosSalas(1,:), puntosSalas(2:end,:), camF_9, infoF_9, camA_9, nombresSalas);
exportgraphics(fig5, fullfile(carpetaSalida, '05_fm2_tour_9_salas.png'), 'Resolution', 220);
close(fig5);
fprintf('  [05/12] 05_fm2_tour_9_salas.png\n');

distObsReal = bwdist(logical(ocupacion)) * resolucion;
mA = metricasRuta(camA_9, distObsReal, mapa, resolucion);
mF = metricasRuta(camF_9, distObsReal, mapa, resolucion);

fig6 = figure('Color', 'w', 'Position', [80, 100, 1320, 400]);
titulosBar = {'Distancia total (m)', 'Holgura minima (m)', 'Holgura media (m)', ...
    'Giro acumulado (rad)', 'Tiempo calculo (s)'};
valsA = [mA.longitud, mA.holguraMin, mA.holguraMedia, mA.giroAcumulado, tiempoA9];
valsF = [mF.longitud, mF.holguraMin, mF.holguraMedia, mF.giroAcumulado, infoF_9.tiempoCalculo];

for i = 1:5
    subplot(1, 5, i);
    b = bar(categorical({'A*', 'FM^2'}), [valsA(i), valsF(i)], 0.55);
    b.FaceColor = 'flat';
    b.CData(1,:) = [0.20 0.48 0.85];
    b.CData(2,:) = [0.85 0.22 0.20];
    grid on;
    title(titulosBar{i}, 'FontSize', 10);
    ylim([0, max(valsA(i), valsF(i)) * 1.25]);
    text(1, valsA(i), sprintf(' %.2f', valsA(i)), 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', 'FontWeight', 'bold', 'FontSize', 9);
    text(2, valsF(i), sprintf(' %.2f', valsF(i)), 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', 'FontWeight', 'bold', 'FontSize', 9);
end
sgtitle('Comparativa Cuantitativa de Planificadores (Tour 9 Salas): A* vs FM^2', 'FontWeight', 'bold');
exportgraphics(fig6, fullfile(carpetaSalida, '06_comparativa_metricas_AStar_vs_FM2.png'), 'Resolution', 220);
close(fig6);
fprintf('  [06/12] 06_comparativa_metricas_AStar_vs_FM2.png\n');

%% 07. Recorrido teleoperado: Real vs Odometria vs EKF
rng(2026);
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

N_tel = sum(comandos(:,3));
datosTel.odo  = zeros(3, N_tel);
datosTel.real = zeros(3, N_tel);
datosTel.lm   = cell(1, N_tel);
histOdoTel    = zeros(3, N_tel);
histEKFTel    = zeros(3, N_tel);
histNLM       = zeros(1, N_tel);

xReal = [1.8; 1.5; 0.0];
odo   = [0; 0; 0];
odoPrev = odo';
poseOdo = xReal;
Xk = [2.1; 1.2; 0.15];
Pk = diag([0.1, 0.1, 0.05]);

idx = 0;
for tramo = 1:size(comandos, 1)
    vCmd = comandos(tramo, 1);
    wCmd = comandos(tramo, 2);
    for k = 1:comandos(tramo, 3)
        idx = idx + 1;
        ddR  = vCmd * dt;
        dthR = wCmd * dt;
        xReal(1) = xReal(1) + ddR * cos(xReal(3) + dthR/2);
        xReal(2) = xReal(2) + ddR * sin(xReal(3) + dthR/2);
        xReal(3) = normalizarAngulo(xReal(3) + dthR);

        ddO  = ddR  + sqrt(alpha_d * abs(ddR))   * randn();
        dthO = dthR + sqrt(alpha_th * abs(dthR)) * randn();
        odo(1) = odo(1) + ddO * cos(odo(3) + dthO/2);
        odo(2) = odo(2) + ddO * sin(odo(3) + dthO/2);
        odo(3) = normalizarAngulo(odo(3) + dthO);

        poseOdo(1) = poseOdo(1) + ddO * cos(poseOdo(3) + dthO/2);
        poseOdo(2) = poseOdo(2) + ddO * sin(poseOdo(3) + dthO/2);
        poseOdo(3) = normalizarAngulo(poseOdo(3) + dthO);

        lm = simularBalizasConOclusion(xReal, balizasMapa, ocupacion, mapa, resolucion, R_dist, R_ang);

        [Xk, Pk, odoPrev] = EKF(Xk, Pk, odoPrev, odo', lm, balizasMapa, alpha_d, alpha_th, R_dist, R_ang);

        datosTel.odo(:, idx)  = odo;
        datosTel.real(:, idx) = xReal;
        datosTel.lm{idx}      = lm;
        histOdoTel(:, idx)    = poseOdo;
        histEKFTel(:, idx)    = Xk;
        histNLM(idx)          = numel(lm.id);
    end
end

errOdoPos = hypot(datosTel.real(1,:) - histOdoTel(1,:), datosTel.real(2,:) - histOdoTel(2,:));
errEKFPos = hypot(datosTel.real(1,:) - histEKFTel(1,:), datosTel.real(2,:) - histEKFTel(2,:));
tTel = (0:N_tel-1) * dt;

fig7 = figure('Color', 'w', 'Position', [80, 80, 1280, 560]);
subplot(1, 2, 1);
imagesc(xLim, yLim, ocupacion); set(gca, 'YDir', 'normal'); axis equal; axis tight; grid on;
colormap(gca, [0.97 0.97 0.98; 0.22 0.22 0.25]); hold on;
plot(datosTel.real(1,:), datosTel.real(2,:), 'k-',  'LineWidth', 2.2);
plot(histOdoTel(1,:),    histOdoTel(2,:),    'r--', 'LineWidth', 1.4);
plot(histEKFTel(1,:),    histEKFTel(2,:),    'b-',  'LineWidth', 1.6);
plot(balizasMapa(:,2),   balizasMapa(:,3),   'g^',  'MarkerFaceColor', 'g', 'MarkerSize', 7);
legend('Trayectoria Real', 'Odometria Pura', 'Estimacion EKF', 'Balizas (10)', 'Location', 'northwest');
xlabel('X (m)'); ylabel('Y (m)');
title('Localizacion EKF en Recorrido Teleoperado (Salas 1-2-3-6-9)');

subplot(2, 2, 2);
plot(tTel, errOdoPos, 'r--', 'LineWidth', 1.4); hold on;
plot(tTel, errEKFPos, 'b-',  'LineWidth', 1.6); grid on;
ylabel('Error de posicion (m)');
legend(sprintf('Odometria (RMS=%.3f m)', sqrt(mean(errOdoPos.^2))), ...
       sprintf('EKF (RMS=%.3f m)', sqrt(mean(errEKFPos.^2))), 'Location', 'northwest');
title('Evolucion del Error de Localizacion');

subplot(2, 2, 4);
stairs(tTel, histNLM, 'Color', [0.1 0.6 0.25], 'LineWidth', 1.3); grid on;
xlabel('Tiempo (s)'); ylabel('N. balizas visibles');
ylim([-0.2, max(histNLM) + 0.8]);
title('Balizas Visibles por el LiDAR LMS100 (con oclusion de paredes)');
exportgraphics(fig7, fullfile(carpetaSalida, '07_localizacion_real_odo_ekf.png'), 'Resolution', 220);
close(fig7);
fprintf('  [07/12] 07_localizacion_real_odo_ekf.png\n');

%% 08-11. Sensibilidad EKF (P0, Q, R, modelo y balizas)
cfgBase.X0     = [2.2; 1.1; 0.25];
cfgBase.P0     = diag([0.2, 0.2, 0.1]);
cfgBase.esc_Q  = 1.0;
cfgBase.esc_R  = 1.0;
cfgBase.modo   = 'dist_ang';
cfgBase.ids_ok = 1:10;

% Exp 1: P0
c1a = cfgBase; c1a.X0 = [2.6; 0.8; 0.4]; c1a.P0 = diag([1e-5, 1e-5, 1e-5]);
c1b = cfgBase; c1b.X0 = [2.6; 0.8; 0.4]; c1b.P0 = diag([0.5,  0.5,  0.2]);
c1c = cfgBase; c1c.X0 = [2.6; 0.8; 0.4]; c1c.P0 = diag([10.0, 10.0, 2.0]);
r1a = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c1a);
r1b = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c1b);
r1c = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c1c);

fig8 = figure('Color', 'w', 'Position', [80, 100, 920, 560]);
subplot(2,1,1);
plot(1:250, r1a.err_pos(1:250), 'r-',  'LineWidth', 1.4); hold on;
plot(1:250, r1b.err_pos(1:250), 'b-',  'LineWidth', 1.6);
plot(1:250, r1c.err_pos(1:250), 'g--', 'LineWidth', 1.4); grid on;
ylabel('Error Posicion (m)');
title('Experimento 1: Influencia de P(0|0) en la Convergencia Inicial');
legend(sprintf('P_0 = 10^{-5} (Rigida, RMS=%.3f m)', r1a.rms_pos), ...
       sprintf('P_0 = 0.5 (Equilibrada, RMS=%.3f m)', r1b.rms_pos), ...
       sprintf('P_0 = 10 (Muy abierta, RMS=%.3f m)', r1c.rms_pos), 'Location', 'northeast');
subplot(2,1,2);
semilogy(1:250, r1a.traza_P(1:250), 'r-',  'LineWidth', 1.4); hold on;
semilogy(1:250, r1b.traza_P(1:250), 'b-',  'LineWidth', 1.6);
semilogy(1:250, r1c.traza_P(1:250), 'g--', 'LineWidth', 1.4); grid on;
ylabel('Traza P(k|k) [escala log]'); xlabel('Iteracion (k)');
exportgraphics(fig8, fullfile(carpetaSalida, '08_sensibilidad_P0.png'), 'Resolution', 220);
close(fig8);
fprintf('  [08/12] 08_sensibilidad_P0.png\n');

% Exp 2: Q(k)
c2a = cfgBase; c2a.esc_Q = 0.01;
c2b = cfgBase; c2b.esc_Q = 1.0;
c2c = cfgBase; c2c.esc_Q = 100;
r2a = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c2a);
r2b = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c2b);
r2c = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c2c);

fig9 = figure('Color', 'w', 'Position', [80, 100, 920, 560]);
subplot(2,1,1);
plot(r2a.err_pos, 'r-', 'LineWidth', 1.3); hold on;
plot(r2b.err_pos, 'b-', 'LineWidth', 1.5);
plot(r2c.err_pos, 'm-', 'LineWidth', 1.1); grid on;
ylabel('Error Posicion (m)');
title('Experimento 2: Influencia de la Matriz de Ruido de Proceso Q(k)');
legend(sprintf('0.01\\cdotQ_{cal} (RMS=%.3f m)', r2a.rms_pos), ...
       sprintf('Q_{cal} calibrada (RMS=%.3f m)', r2b.rms_pos), ...
       sprintf('100\\cdotQ_{cal} (RMS=%.3f m)',  r2c.rms_pos), 'Location', 'northeast');
subplot(2,1,2);
semilogy(r2a.traza_P, 'r-', 'LineWidth', 1.2); hold on;
semilogy(r2b.traza_P, 'b-', 'LineWidth', 1.5);
semilogy(r2c.traza_P, 'm-', 'LineWidth', 1.1); grid on;
ylabel('Traza P(k|k) [escala log]'); xlabel('Iteracion (k)');
exportgraphics(fig9, fullfile(carpetaSalida, '09_sensibilidad_Q.png'), 'Resolution', 220);
close(fig9);
fprintf('  [09/12] 09_sensibilidad_Q.png\n');

% Exp 3: R(k)
c3a = cfgBase; c3a.esc_R = 0.01;
c3b = cfgBase; c3b.esc_R = 1.0;
c3c = cfgBase; c3c.esc_R = 100;
r3a = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c3a);
r3b = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c3b);
r3c = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c3c);

fig10 = figure('Color', 'w', 'Position', [80, 100, 920, 560]);
subplot(2,1,1);
plot(r3a.err_pos, 'r-',  'LineWidth', 1.1); hold on;
plot(r3b.err_pos, 'b-',  'LineWidth', 1.5);
plot(r3c.err_pos, 'k--', 'LineWidth', 1.3); grid on;
ylabel('Error Posicion (m)');
title('Experimento 3: Influencia de la Matriz de Ruido de Observacion R(k)');
legend(sprintf('0.01\\cdotR_{cal} (RMS=%.3f m)', r3a.rms_pos), ...
       sprintf('R_{cal} calibrada (RMS=%.3f m)', r3b.rms_pos), ...
       sprintf('100\\cdotR_{cal} (RMS=%.3f m)',  r3c.rms_pos), 'Location', 'northeast');
subplot(2,1,2);
semilogy(r3a.traza_P, 'r-',  'LineWidth', 1.1); hold on;
semilogy(r3b.traza_P, 'b-',  'LineWidth', 1.5);
semilogy(r3c.traza_P, 'k--', 'LineWidth', 1.3); grid on;
ylabel('Traza P(k|k) [escala log]'); xlabel('Iteracion (k)');
exportgraphics(fig10, fullfile(carpetaSalida, '10_sensibilidad_R.png'), 'Resolution', 220);
close(fig10);
fprintf('  [10/12] 10_sensibilidad_R.png\n');

% Exp 4: Modelo de observacion y densidad de balizas
c4a = cfgBase;
c4b = cfgBase; c4b.modo = 'solo_ang';
c4c = cfgBase; c4c.ids_ok = [1, 3, 5, 7];
r4a = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c4a);
r4b = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c4b);
r4c = ejecutar_ekf(datosTel, balizasMapa, alpha_d, alpha_th, R_dist, R_ang, c4c);

fig11 = figure('Color', 'w', 'Position', [80, 100, 920, 560]);
subplot(2,1,1);
plot(r4a.err_pos, 'b-',  'LineWidth', 1.5); hold on;
plot(r4b.err_pos, 'r--', 'LineWidth', 1.3);
plot(r4c.err_pos, 'g-',  'LineWidth', 1.3); grid on;
ylabel('Error Posicion (m)');
title('Experimento 4: Modelo de Observacion y Densidad de Balizas en el Mapa');
legend(sprintf('Propuesto: Dist+Ang, 10 balizas (RMS=%.3f m)', r4a.rms_pos), ...
       sprintf('Ejemplo kalman.m: Solo Angulo (RMS=%.3f m)',   r4b.rms_pos), ...
       sprintf('Mapa disperso: 4 balizas [1,3,5,7] (RMS=%.3f m)', r4c.rms_pos), ...
       'Location', 'northeast');
subplot(2,1,2);
semilogy(r4a.traza_P, 'b-',  'LineWidth', 1.5); hold on;
semilogy(r4b.traza_P, 'r--', 'LineWidth', 1.3);
semilogy(r4c.traza_P, 'g-',  'LineWidth', 1.3); grid on;
ylabel('Traza P(k|k) [escala log]'); xlabel('Iteracion (k)');
exportgraphics(fig11, fullfile(carpetaSalida, '11_sensibilidad_modelo_y_balizas.png'), 'Resolution', 220);
close(fig11);
fprintf('  [11/12] 11_sensibilidad_modelo_y_balizas.png\n');

%% 12. Navegacion integrada (FM2 + EKF + LookAhead)
cfgNav.dt = 0.10;
cfgNav.velocidadLineal = 0.30;
cfgNav.velocidadAngularMax = 0.85;
cfgNav.KpAngular = 1.8;
cfgNav.umbralGiro = 0.65;
cfgNav.radioLlegada = 0.15;
cfgNav.distanciaLookAhead = 0.30;

rng(7);
xR = [puntosSalas(1,1); puntosSalas(1,2); 0.0];
Xk = xR + [0.15; -0.15; 0.08];
Pk = 0.5 * eye(3);
odo = [0; 0; 0];
odoPrev = odo';

trayReal = []; trayEKF = []; errEKF_nav = []; errRuta_nav = [];
vHist = []; wHist = []; tNav = [];

kGlobal = 0;
for t = 1:numel(infoF_9.tramos)
    camTramo = camF_9(infoF_9.tramos(t).idxInicio:infoF_9.tramos(t).idxFin, :);
    objTramo = infoF_9.tramos(t).objetivo;
    rMeta = 0.25;
    if t == numel(infoF_9.tramos), rMeta = cfgNav.radioLlegada; end

    for s = 1:4000
        kGlobal = kGlobal + 1;
        lm = simularBalizasConOclusion(xR, balizasMapa, ocupacion, mapa, resolucion, R_dist, R_ang);
        [Xk, Pk, odoPrev] = EKF(Xk, Pk, odoPrev, odo', lm, balizasMapa, alpha_d, alpha_th, R_dist, R_ang);

        trayReal(end+1, :)   = xR(1:2)'; %#ok<AGROW>
        trayEKF(end+1, :)    = Xk(1:2)'; %#ok<AGROW>
        errEKF_nav(end+1, 1) = norm(xR(1:2) - Xk(1:2)); %#ok<AGROW>
        errRuta_nav(end+1,1) = distanciaPuntoRuta(xR(1:2)', camTramo); %#ok<AGROW>
        tNav(end+1, 1)       = (kGlobal - 1) * cfgNav.dt; %#ok<AGROW>

        if norm(objTramo - Xk(1:2)') <= rMeta
            break;
        end

        [v, w] = ControladorLookaHead(Xk(1:2)', Xk(3), camTramo, objTramo, cfgNav);
        vHist(end+1, 1) = v; %#ok<AGROW>
        wHist(end+1, 1) = w; %#ok<AGROW>

        ddR = v * cfgNav.dt; dthR = w * cfgNav.dt;
        xR(1) = xR(1) + ddR * cos(xR(3) + dthR/2);
        xR(2) = xR(2) + ddR * sin(xR(3) + dthR/2);
        xR(3) = normalizarAngulo(xR(3) + dthR);

        ddO  = ddR  + sqrt(alpha_d * abs(ddR))   * randn();
        dthO = dthR + sqrt(alpha_th * abs(dthR)) * randn();
        odo(1) = odo(1) + ddO * cos(odo(3) + dthO/2);
        odo(2) = odo(2) + ddO * sin(odo(3) + dthO/2);
        odo(3) = normalizarAngulo(odo(3) + dthO);
    end
end

fig12 = figure('Color', 'w', 'Position', [60, 60, 1380, 640]);
subplot(2, 2, [1 3]);
imagesc(xLim, yLim, ocupacion); set(gca, 'YDir', 'normal'); axis equal; axis tight; grid on;
colormap(gca, [0.97 0.97 0.98; 0.18 0.18 0.22]); hold on;
plot(camF_9(:,1),   camF_9(:,2),   'c--', 'LineWidth', 2.0);
plot(trayReal(:,1), trayReal(:,2), 'k-',  'LineWidth', 2.0);
plot(trayEKF(:,1),  trayEKF(:,2),  'r-',  'LineWidth', 1.2);
plot(puntosSalas(:,1), puntosSalas(:,2), 'ko', 'MarkerFaceColor', [1 0.85 0.1], 'MarkerSize', 6);
legend('Ruta Planificada FM^2', 'Trayectoria Real', 'Estimacion EKF', 'Puntos 9 Salas', 'Location', 'northwest');
xlabel('X (m)'); ylabel('Y (m)');
title('Navegacion Integrada Completa (FM^2 + EKF + Look-Ahead)');

subplot(2, 2, 2);
plot(tNav, errRuta_nav, 'b-', 'LineWidth', 1.2); hold on;
plot(tNav, errEKF_nav,  'r-', 'LineWidth', 1.2); grid on;
ylabel('Error (m)');
legend(sprintf('Error seguimiento ruta (RMS=%.3f m)', sqrt(mean(errRuta_nav.^2))), ...
       sprintf('Error localizacion EKF (RMS=%.3f m)', sqrt(mean(errEKF_nav.^2))), ...
       'Location', 'northeast');
title('Errores de Seguimiento y Localizacion durante el Tour Completo');

subplot(2, 2, 4);
tVel = tNav(1:numel(vHist));
plot(tVel, vHist, 'b-', 'LineWidth', 1.1); hold on;
plot(tVel, wHist, 'r-', 'LineWidth', 1.0); grid on;
xlabel('Tiempo simulado (s)'); ylabel('v (m/s), \omega (rad/s)');
legend('Velocidad lineal v (m/s)', 'Velocidad angular \omega (rad/s)', 'Location', 'southwest');
title('Acciones de Control Generadas por ControladorLookaHead');

exportgraphics(fig12, fullfile(carpetaSalida, '12_navegacion_integrada_9_salas.png'), 'Resolution', 220);
close(fig12);
fprintf('  [12/12] 12_navegacion_integrada_9_salas.png\n');

fprintf('\n>>> 12 GRAFICAS GENERADAS EN: %s <<<\n', carpetaSalida);

%% Funciones auxiliares
function m = metricasRuta(caminoXY, distObsReal, mapa, resolucion)
    difs = diff(caminoXY, 1, 1);
    m.longitud = sum(hypot(difs(:,1), difs(:,2)));
    [nF, nC] = size(distObsReal);
    [cols, fils] = MetrosAPixeles(caminoXY, mapa, resolucion);
    cols = max(1, min(nC, cols));
    fils = max(1, min(nF, fils));
    h = distObsReal(sub2ind([nF, nC], fils, cols));
    m.holguraMin   = min(h);
    m.holguraMedia = mean(h);
    angs = atan2(difs(:,2), difs(:,1));
    dAng = atan2(sin(diff(angs)), cos(diff(angs)));
    m.giroAcumulado = sum(abs(dAng));
end

function lm = simularBalizasConOclusion(xReal, balizasMapa, ocupacion, mapa, res, R_dist, R_ang)
    Lx = 0.1;
    xL = xReal(1) + Lx * cos(xReal(3));
    yL = xReal(2) + Lx * sin(xReal(3));
    lm = struct('id', [], 'distance', [], 'angle', []);
    [nF, nC] = size(ocupacion);
    [cL, fL] = MetrosAPixeles([xL, yL], mapa, res);

    for b = 1:size(balizasMapa, 1)
        xb = balizasMapa(b, 2);
        yb = balizasMapa(b, 3);
        dx = xb - xL; dy = yb - yL;
        d = hypot(dx, dy);
        ang = normalizarAngulo(atan2(dy, dx) - xReal(3));
        if d > 20.0 || abs(ang) > 3*pi/4
            continue;
        end
        [cB, fB] = MetrosAPixeles([xb, yb], mapa, res);
        nPts = max(abs(cB - cL), abs(fB - fL)) + 1;
        cc = max(1, min(nC, round(linspace(cL, cB, nPts))));
        ff = max(1, min(nF, round(linspace(fL, fB, nPts))));
        if nPts > 4
            ccCheck = cc(2:end-2);
            ffCheck = ff(2:end-2);
            if any(ocupacion(sub2ind([nF, nC], ffCheck, ccCheck)))
                continue;
            end
        end
        lm.id(end+1)       = balizasMapa(b, 1);
        lm.distance(end+1) = d + sqrt(R_dist) * randn();
        lm.angle(end+1)    = normalizarAngulo(ang + sqrt(R_ang) * randn());
    end
end
