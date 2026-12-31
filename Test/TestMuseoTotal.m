% Recorrido autonomo de Marvin por las 9 salas con FM2 + EKF + LookAhead
clc;
clear;
close all;

raizProyecto = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(raizProyecto));

mapa = LeerMapaApolo(fullfile(raizProyecto, 'MapaMuseo.xml'));
puntosVisita = PuntosSalasMuseo(); % Usar PuntosTotalMuseo() para cobertura densa

planificador = @PlanificadorFM2;   % @PlanificadorAStar para comparar
controlador  = @ControladorLookaHead;

resultado = NavegarMuseo(puntosVisita, planificador, controlador, mapa);
