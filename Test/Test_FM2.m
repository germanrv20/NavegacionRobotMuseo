%% Test_FM2.m - Comparativa FM2 vs A* recorriendo las 9 salas del museo (sin Apolo)

clear;
clc;
close all;

raizProyecto = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(raizProyecto));

%% Mapa y recorrido por las 9 salas
rutaMapa = fullfile(raizProyecto, 'MapaMuseo.xml');
mapa = LeerMapaApolo(rutaMapa);
[ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa);

[puntosSalas, nombresSalas] = PuntosSalasMuseo();
inicioXY = puntosSalas(1, :);
destinos = puntosSalas(2:end, :);

fprintf('\n==============================================================\n');
fprintf('  TOUR COMPLETO POR LAS 9 SALAS: FM2 vs A*\n');
fprintf('==============================================================\n');
fprintf('Secuencia: %s\n', strjoin(nombresSalas, ' -> '));

%% Planificador A* (referencia)
tAStar = tic;
caminoAStar = zeros(0, 2);
distAStarTotal = 0;

for k = 1:size(puntosSalas, 1) - 1
    [tramoA, infoA] = PlanificadorAStar( ...
        ocupacionInflada, puntosSalas(k, :), puntosSalas(k+1, :), ...
        mapa, resolucion);
    if ~infoA.encontrado
        error('A* no encontro camino en el tramo %d (%s -> %s).', ...
            k, nombresSalas{k}, nombresSalas{k+1});
    end
    if isempty(caminoAStar)
        caminoAStar = tramoA;
    else
        caminoAStar = [caminoAStar; tramoA(2:end, :)]; %#ok<AGROW>
    end
    distAStarTotal = distAStarTotal + infoA.distancia;
end
tiempoAStar = toc(tAStar);

%% Planificador FM2 multitramo
cfgFM2.distanciaSaturacion = 1.60;
cfgFM2.exponenteVelocidad  = 1.50;
cfgFM2.pasoGradiente       = 0.35;
cfgFM2.paradaTemprana      = true;
cfgFM2.verbose             = true;

[caminoFM2, infoFM2] = PlanificadorFM2( ...
    ocupacionInflada, inicioXY, destinos, mapa, resolucion, cfgFM2);

%% Metricas y visualizacion
fprintf('\n--- DESGLOSE POR TRAMOS (FM2) ---\n');
for k = 1:numel(infoFM2.tramos)
    fprintf('  Tramo %d: %-11s -> %-11s | %5.2f m | %5d nodos\n', ...
        k, nombresSalas{k}, nombresSalas{k+1}, ...
        infoFM2.tramos(k).distancia, infoFM2.tramos(k).iteraciones);
end

distObsReal = bwdist(logical(ocupacion)) * resolucion;

metricasA = calcularMetricasRuta(caminoAStar, distObsReal, mapa, resolucion);
metricasF = calcularMetricasRuta(caminoFM2,   distObsReal, mapa, resolucion);

fprintf('\n====================================================================\n');
fprintf('METRICA (TOUR 9 SALAS)         |        A*        |       FM2       \n');
fprintf('--------------------------------------------------------------------\n');
fprintf('Distancia total (m)            |     %7.2f      |     %7.2f\n', metricasA.longitud, metricasF.longitud);
fprintf('Holgura minima a paredes (m)   |     %7.2f      |     %7.2f\n', metricasA.holguraMin, metricasF.holguraMin);
fprintf('Holgura media a paredes (m)    |     %7.2f      |     %7.2f\n', metricasA.holguraMedia, metricasF.holguraMedia);
fprintf('Cambio angular acumulado (rad) |     %7.2f      |     %7.2f\n', metricasA.giroAcumulado, metricasF.giroAcumulado);
fprintf('Tiempo de calculo total (s)    |     %7.3f      |     %7.3f\n', tiempoAStar, infoFM2.tiempoCalculo);
fprintf('====================================================================\n');

PlotFM2(mapa, ocupacion, inicioXY, destinos, caminoFM2, infoFM2, caminoAStar, nombresSalas);

function m = calcularMetricasRuta(caminoXY, distObsReal, mapa, resolucion)
    if isempty(caminoXY) || size(caminoXY, 1) < 2
        m = struct('longitud', inf, 'holguraMin', 0, 'holguraMedia', 0, 'giroAcumulado', inf);
        return;
    end
    difs = diff(caminoXY, 1, 1);
    m.longitud = sum(hypot(difs(:, 1), difs(:, 2)));

    [nF, nC] = size(distObsReal);
    [cols, fils] = MetrosAPixeles(caminoXY, mapa, resolucion);
    cols = max(1, min(nC, cols));
    fils = max(1, min(nF, fils));
    holguras = distObsReal(sub2ind([nF, nC], fils, cols));
    m.holguraMin   = min(holguras);
    m.holguraMedia = mean(holguras);

    angulos = atan2(difs(:, 2), difs(:, 1));
    dAng = diff(angulos);
    dAng = atan2(sin(dAng), cos(dAng));
    m.giroAcumulado = sum(abs(dAng));
end
