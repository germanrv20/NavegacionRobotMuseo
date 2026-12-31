
clc;
clear;
close all;

% Cargar mapa
mapa = LeerMapaApolo('MapaMuseo.xml');

% Obtener todos los puntos de cobertura
puntosCobertura = PuntosTotalMuseo();

% Seleccionar planificador y controlador
planificador = @PlanificadorAStar;
controlador = @ControladorLookaHead;

% Ejecutar navegacion por todos los puntos
resultado = NavegarMuseo( ...
    puntosCobertura, planificador, controlador, mapa);
