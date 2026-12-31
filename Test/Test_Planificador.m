% Prueba del mapa de ocupacion y planificador A* (sin Apolo)
clear;
clc;
close all;

raizProyecto = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(raizProyecto));

mapa = LeerMapaApolo(fullfile(raizProyecto, 'MapaMuseo.xml'));
PlotMapaXml(mapa);

[ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa);
PlotMapaOcupacion(mapa, ocupacion, 'Mapa de ocupacion original');
PlotMapaOcupacion(mapa, ocupacionInflada, 'Mapa de ocupacion con obstaculos inflados');

inicioXY = [1.8, 1.5];
objetivoXY = input('Introduce el objetivo [x y] en metros: ');

[caminoXY, info] = PlanificadorAStar(ocupacionInflada, inicioXY, objetivoXY, mapa, resolucion);
PlotAstar(mapa, ocupacion, inicioXY, objetivoXY, caminoXY, info.encontrado);
