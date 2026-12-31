%% Navegacion autonoma FM2 + EKF + LookAhead en Apolo
raizProyecto = fileparts(mfilename('fullpath'));
addpath(genpath(raizProyecto));
load(fullfile(raizProyecto, 'parametros_calibracion.mat'));

clc;

%% 1. Configuracion
cfgNav.nombreMapa = fullfile(raizProyecto, 'MapaMuseo.xml');
cfgNav.nombreRobot = 'Marvin';
cfgNav.nombreLaser = 'LMS100';

cfgNav.dt = 0.10;
cfgNav.velocidadLineal = 0.30;
cfgNav.velocidadAngularMax = 0.85;
cfgNav.KpAngular = 1.8;
cfgNav.umbralGiro = 0.65;
cfgNav.radioLlegada = 0.15;
cfgNav.distanciaLookAhead = 0.30;
cfgNav.maxIteraciones = 100000;
cfgNav.mostrarEstadoCada = 20;

% Covarianza inicial
P0 = 0.5 * eye(3);

fprintf('\n============================================\n');
fprintf('       NAVEGACION FM2 + EKF DE MARVIN\n');
fprintf('       Visualizacion en el simulador Apolo\n');
fprintf('============================================\n');

%% 2. Cargar mapa y balizas
fprintf('\n Leyendo mapa y construyendo ocupacion...\n');

mapa = LeerMapaApolo(cfgNav.nombreMapa);
[ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa);
balizasMapa = construirMapaBalizas();

%% 3. Inicializar EKF
fprintf('\n Inicializando pose y odometria...\n');

apoloUpdate();

poseInicial = apoloGetLocationMRobot(cfgNav.nombreRobot);
odoPrev = apoloGetOdometry(cfgNav.nombreRobot);

% Inicializacion usando la pose actual de Apolo.
Xk = [poseInicial(1); poseInicial(2); normalizarAngulo(poseInicial(4))];

Pk = P0;

fprintf('Pose inicial: X=%.2f m, Y=%.2f m, theta=%.2f rad\n', Xk);

%% 4. Pedir destino (o pulsar Enter para recorrer las 9 salas) y planificar
objetivoXY = input('\nIntroduce el destino [x y] en metros (o pulsa Enter para recorrer las 9 salas): ');

if isempty(objetivoXY)
    [puntosSalas, nombresSalas] = PuntosSalasMuseo();
    destinos = puntosSalas(2:end, :);
    objetivoFinalXY = destinos(end, :);
    fprintf('\n  Calculando recorrido por las 9 salas con FM2...\n');
else
    if ~isnumeric(objetivoXY) || numel(objetivoXY) ~= 2 || ...
            any(~isfinite(objetivoXY))
        error('El destino debe ser un vector numerico [x y].');
    end
    destinos = reshape(objetivoXY, 1, 2);
    objetivoFinalXY = destinos;
    nombresSalas = {};
    fprintf('\n  Calculando ruta con FM2...\n');
end

%% PLANIFICADOR (cambiar a PlanificadorAStar para un unico destino)
[caminoXY, info] = PlanificadorFM2(ocupacionInflada, Xk(1:2)', destinos, mapa, resolucion);

encontrado = isfield(info, 'encontrado') && info.encontrado && ~isempty(caminoXY);

PlotFM2(mapa, ocupacion, Xk(1:2)', destinos, caminoXY, info, [], nombresSalas);

if ~encontrado
    fprintf('No se ha encontrado una ruta.\n');
    fprintf('Comprueba que el destino esta dentro del mapa y en una celda libre.\n');
    return;
end

fprintf('Ruta encontrada: %.2f m, %d puntos.\n', ...
    info.distancia, size(caminoXY, 1));

%% 5. Navegacion con EKF y seguimiento de la trayectoria FM2 (tramo a tramo)
fprintf('\n Iniciando movimiento de Marvin en Apolo...\n');

terminado = false;
colision = false;
motivoParada = 'maximo de iteraciones alcanzado';
iterGlobal = 0;

try
    numTramos = numel(info.tramos);
    for t = 1:numTramos
        caminoTramo = caminoXY(info.tramos(t).idxInicio:info.tramos(t).idxFin, :);
        objTramo    = info.tramos(t).objetivo;

        if numTramos > 1
            fprintf('\n--- Tramo %d/%d -> destino [%.2f, %.2f] ---\n', ...
                t, numTramos, objTramo(1), objTramo(2));
        end

        tramoAlcanzado = false;
        while iterGlobal < cfgNav.maxIteraciones
            iterGlobal = iterGlobal + 1;

            apoloUpdate();

            odoCurr = apoloGetOdometry(cfgNav.nombreRobot);
            lm = apoloGetLaserLandMarks(cfgNav.nombreLaser);

            [Xk, Pk, odoPrev] = EKF(Xk, Pk, odoPrev, odoCurr, ...
                lm, balizasMapa, alpha_d, alpha_th, ...
                R_dist, R_ang);

            posicionEKF = Xk(1:2)';
            thetaEKF = Xk(3);

            errorTramo = norm(objTramo - posicionEKF);
            radioMeta = cfgNav.radioLlegada;
            if t < numTramos
                radioMeta = max(cfgNav.radioLlegada, 0.25);
            end

            if errorTramo <= radioMeta
                tramoAlcanzado = true;
                break;
            end

            [v, omega] = ControladorLookaHead( ...
                posicionEKF, thetaEKF, caminoTramo, objTramo, cfgNav);

            movimientoCorrecto = apoloMoveMRobot( ...
                cfgNav.nombreRobot, [v, omega], cfgNav.dt);

            apoloUpdate();
            pause(0.01);

            if ~movimientoCorrecto
                colision = true;
                motivoParada = 'Apolo ha indicado colision o falta de suelo';

                fprintf('\nMovimiento interrumpido: %s.\n', motivoParada);
                break;
            end
        end

        if colision || ~tramoAlcanzado
            break;
        end
    end

    if ~colision && tramoAlcanzado && t == numTramos
        terminado = true;
        motivoParada = 'destino alcanzado segun EKF';
    end

    % Detener el robot siempre que se salga normalmente del bucle.
    apoloMoveMRobot(cfgNav.nombreRobot, [0, 0], cfgNav.dt);
    apoloUpdate();

catch ME

    % Parada de seguridad ante cualquier error.
    try
        apoloMoveMRobot(cfgNav.nombreRobot, [0, 0], cfgNav.dt);
        apoloUpdate();
    catch
    end

    rethrow(ME);
end

%% Resumen
poseFinal = apoloGetLocationMRobot(cfgNav.nombreRobot);

fprintf('\n============================================\n');

if terminado
    fprintf('OBJETIVO ALCANZADO\n');
elseif colision
    fprintf('NAVEGACION INTERRUMPIDA POR APOLO\n');
else
    fprintf('NAVEGACION FINALIZADA: %s\n', motivoParada);
end

fprintf('Pose estimada EKF: X=%.2f m, Y=%.2f m, theta=%.2f rad\n', Xk);
fprintf('Pose real Apolo:   X=%.2f m, Y=%.2f m, yaw=%.2f rad\n', ...
    poseFinal(1), poseFinal(2), poseFinal(4));

fprintf('Distancia EKF al destino: %.2f m\n', norm(objetivoFinalXY - Xk(1:2)'));

fprintf('============================================\n');