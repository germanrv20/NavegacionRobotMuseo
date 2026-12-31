

clear;
clc;
close all;


%% 1. Leer el escenario

mapa = LeerMapaApolo('MapaMuseo.xml');
PlotMapaXml(mapa);

%% 2. Crear el mapa de ocupacion

[ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa);

% Representar mapa original
PlotMapaOcupacion(mapa, ocupacion, 'Mapa de ocupacion original');

% Representar mapa con obstaculos inflados
PlotMapaOcupacion(mapa, ocupacionInflada, 'Mapa de ocupacion con obstaculos inflados');


%% 4. Definir inicio y objetivo

% Posicion inicial de Marvin en coordenadas del mundo
inicioXY = [1.8, 1.5];

% Introducir la posicion objetivo en metros
objetivoXY = input('Introduce el objetivo [x y] en metros: ');

%% 5. Ejecutar A*

[caminoXY, info] = PlanificadorAStar( ...
ocupacionInflada, ...
inicioXY, ...
objetivoXY, ...
mapa, ...
resolucion);

%% 6. Mostrar resultados sobre el mapa ocupacion sin inflar

PlotAstar(mapa, ocupacion, inicioXY, objetivoXY, caminoXY, info.encontrado);

