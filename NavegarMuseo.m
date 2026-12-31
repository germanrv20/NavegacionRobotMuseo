
function resultado = NavegarMuseo(puntosXY, planificador, controlador, mapa)
% Navegacion secuencial de Marvin por una secuencia de puntos (EKF + planificador + controlador).

raizProyecto = fileparts(mfilename('fullpath'));
addpath(genpath(raizProyecto));

load(fullfile(raizProyecto, 'parametros_calibracion.mat'));

%% 1. Comprobar entradas

if ~isnumeric(puntosXY) || size(puntosXY,2) ~= 2 || ...
        isempty(puntosXY) || any(~isfinite(puntosXY(:)))
    error('Los puntos deben ser una matriz numerica Nx2.');
end

if ~isa(planificador, 'function_handle')
    error('El planificador debe ser un manejador de funcion.');
end

if ~isa(controlador, 'function_handle')
    error('El controlador debe ser un manejador de funcion.');
end

if ~isstruct(mapa)
    error('El mapa debe ser una estructura.');
end

numPuntos = size(puntosXY,1);

%% 2. Configuracion

cfgNav.nombreRobot = 'Marvin';
cfgNav.nombreLaser = 'LMS100';

cfgNav.dt = 0.10;
cfgNav.velocidadLineal = 0.30;
cfgNav.velocidadAngularMax = 0.85;
cfgNav.KpAngular = 1.8;
cfgNav.umbralGiro = 0.65;
cfgNav.radioLlegada = 0.15;
cfgNav.distanciaLookAhead = 0.30;
cfgNav.mostrarEstadoCada = 20;

P0 = 0.5 * eye(3);

fprintf('\n============================================\n');
fprintf('       COBERTURA DEL MUSEO CON MARVIN\n');
fprintf('============================================\n');

fprintf('Puntos que debe visitar: %d\n', numPuntos);

%% 3. Construir mapa y balizas

fprintf('\nConstruyendo mapa de ocupacion...\n');

[ocupacion, ocupacionInflada, resolucion] = ...
    CrearMapaNavegacion(mapa);

balizasMapa = construirMapaBalizas();

%% 3b. Filtrar puntos que caen en celdas ocupadas en el mapa inflado
[nF, nC] = size(ocupacionInflada);

[col, fil] = MetrosAPixeles(puntosXY, mapa, resolucion);  

dentro    = fil>=1 & fil<=nF & col>=1 & col<=nC;
invalidos = true(numPuntos,1);                              
idx       = sub2ind([nF nC], fil(dentro), col(dentro));
invalidos(dentro) = ocupacionInflada(idx) ~= 0;

for k = find(invalidos)'
    fprintf('Punto %d [%.2f, %.2f] NO es libre\n', k, puntosXY(k,:));
end
fprintf('%d de %d puntos invalidos\n', sum(invalidos), numPuntos);

puntosXY  = puntosXY(~invalidos,:);
numPuntos = size(puntosXY,1);

%% 4. Inicializar EKF

fprintf('\nInicializando robot y odometria...\n');

apoloUpdate();

poseInicial = apoloGetLocationMRobot(cfgNav.nombreRobot);
odoPrev = apoloGetOdometry(cfgNav.nombreRobot);

Xk = [poseInicial(1);
      poseInicial(2);
      normalizarAngulo(poseInicial(4))];

Pk = P0;

fprintf('Pose inicial: X=%.2f m, Y=%.2f m, theta=%.2f rad\n', ...
    Xk(1), Xk(2), Xk(3));

%% 5. Preparar resultados

iterGlobal = 0;

trayectoriaEKF = [];

puntosVisitados = zeros(0,2);
informacionRutas = cell(numPuntos,1);

colision = false;
terminado = false;

motivoParada = 'Cobertura incompleta';
figRuta = [];
nombrePlanificador = func2str(planificador);

%% 6. Recorrer los puntos uno a uno

try

    for p = 1:numPuntos

        % Seleccionar el siguiente destino
        objetivoXY = puntosXY(p,:);

        fprintf('\n--------------------------------------------\n');
        fprintf('PUNTO %d DE %d\n', p, numPuntos);
        fprintf('Destino: [%.2f, %.2f]\n', ...
            objetivoXY(1), objetivoXY(2));
        fprintf('--------------------------------------------\n');

        % Comprobar si Marvin ya esta en el punto
        errorDestino = norm(objetivoXY - Xk(1:2)');

        if errorDestino <= cfgNav.radioLlegada

            fprintf('Punto %d ya alcanzado.\n', p);

            puntosVisitados(end+1,:) = objetivoXY;

            continue;

        end

        %% 6.1 Calcular ruta al punto actual

        fprintf('Calculando ruta (%s) hasta el punto %d...\n', nombrePlanificador, p);

        try
            [caminoXY, info] = planificador( ...
                ocupacionInflada, Xk(1:2)', ...
                objetivoXY, mapa, resolucion);
        catch ME
            fprintf('Punto %d omitido: %s\n', p, ME.message);
            informacionRutas{p} = struct('encontrado', false);
            continue;
        end

        encontrado = isfield(info,'encontrado') && ...
                     info.encontrado && ~isempty(caminoXY);

        informacionRutas{p} = info;

        if isempty(figRuta) || ~ishandle(figRuta)
            figRuta = figure('Name', sprintf('Navegacion Museo (%s)', nombrePlanificador));
        else
            figure(figRuta);
            clf(figRuta);
        end
        imagesc([mapa.xMin mapa.xMax], [mapa.yMin mapa.yMax], ocupacion);
        set(gca, 'YDir', 'normal'); axis equal; axis tight; grid on;
        colormap(gca, [1 1 1; 0.15 0.15 0.18]);
        hold on;
        plot(puntosXY(:,1), puntosXY(:,2), 'yo', 'MarkerFaceColor', [1 0.85 0.2], 'MarkerSize', 5);
        if ~isempty(trayectoriaEKF)
            plot(trayectoriaEKF(:,1), trayectoriaEKF(:,2), 'g-', 'LineWidth', 1.5);
        end
        if encontrado
            plot(caminoXY(:,1), caminoXY(:,2), 'r-', 'LineWidth', 2.0);
        end
        plot(Xk(1), Xk(2), 'ko', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
        plot(objetivoXY(1), objetivoXY(2), 'kp', 'MarkerFaceColor', 'r', 'MarkerSize', 10);
        xlabel('X (m)'); ylabel('Y (m)');
        title(sprintf('%s | Tramo %d/%d -> [%.2f, %.2f]', ...
            nombrePlanificador, p, numPuntos, objetivoXY(1), objetivoXY(2)), ...
            'Interpreter', 'none');
        hold off;
        drawnow limitrate;

        if ~encontrado

            motivoParada = sprintf( ...
                'No se encontro ruta al punto %d', p);

            fprintf('%s.\n', motivoParada);

            break;

        end

        fprintf('Ruta encontrada: %.2f m\n', info.distancia);

        %% 6.2 Desplazarse hasta alcanzar el punto

        puntoAlcanzado = false;

        while true

            iterGlobal = iterGlobal + 1;

            apoloUpdate();

            odoCurr = apoloGetOdometry(cfgNav.nombreRobot);
            lm = apoloGetLaserLandMarks(cfgNav.nombreLaser);

            [Xk, Pk, odoPrev] = EKF( ...
                Xk, Pk, odoPrev, odoCurr, ...
                lm, balizasMapa, alpha_d, alpha_th, ...
                R_dist, R_ang);

            trayectoriaEKF(end+1,:) = Xk';
            posicionEKF = Xk(1:2)';
            thetaEKF = Xk(3);

            errorDestino = norm(objetivoXY - posicionEKF);
            if errorDestino <= cfgNav.radioLlegada
                puntoAlcanzado = true;
                apoloMoveMRobot(cfgNav.nombreRobot, [0,0], cfgNav.dt);
                apoloUpdate();
                fprintf('\nPUNTO %d ALCANZADO (error: %.3f m)\n', p, errorDestino);
                break;
            end

            [v, omega] = controlador( ...
                posicionEKF, thetaEKF, ...
                caminoXY, objetivoXY, cfgNav);

            movimientoCorrecto = apoloMoveMRobot( ...
                cfgNav.nombreRobot, [v, omega], cfgNav.dt);

            apoloUpdate();
            pause(0.01);

            if ~movimientoCorrecto

    colision = true;

    poseError = apoloGetLocationMRobot(cfgNav.nombreRobot);

    motivoParada = sprintf( ...
        'Movimiento rechazado en el punto %d', p);

    fprintf('\n============================================\n');
    fprintf('MOVIMIENTO RECHAZADO POR APOLO\n');
    fprintf('============================================\n');

    fprintf('Punto actual: %d de %d\n', p, numPuntos);

    fprintf('Posicion del robot:\n');
    fprintf('X = %.3f m\n', poseError(1));
    fprintf('Y = %.3f m\n', poseError(2));

    fprintf('Velocidad solicitada:\n');
    fprintf('v = %.3f m/s\n', v);
    fprintf('omega = %.3f rad/s\n', omega);

    fprintf('Error hasta el destino: %.3f m\n', errorDestino);

    fprintf(['Posibles causas: colision con un objeto ' ...
             'o ausencia de suelo.\n']);

    fprintf('============================================\n');

    break;

end

            % Mostrar estado periodicamente
            if mod(iterGlobal,cfgNav.mostrarEstadoCada) == 0

                fprintf(['Iteracion %d | Punto %d/%d | ' ...
                    'X=%.2f | Y=%.2f | Error=%.2f m\n'], ...
                    iterGlobal, p, numPuntos, ...
                    Xk(1), Xk(2), errorDestino);

            end

        end

        % Si ocurre una colision, detener toda la navegacion
        if colision
            break;
        end

        % Registrar el punto alcanzado
        if puntoAlcanzado

            puntosVisitados(end+1,:) = objetivoXY;

            fprintf('Puntos completados: %d/%d\n', ...
                size(puntosVisitados,1), numPuntos);

        end

        % Al terminar esta iteracion del for,
        % se calcula una nueva ruta al siguiente punto.

    end

    % Detener Marvin al finalizar
    apoloMoveMRobot(cfgNav.nombreRobot, [0,0], cfgNav.dt);
    apoloUpdate();

catch ME

    % Parada de seguridad
    try
        apoloMoveMRobot(cfgNav.nombreRobot, [0,0], cfgNav.dt);
        apoloUpdate();
    catch
    end

    rethrow(ME);

end

%% 7. Resultados finales

poseFinal = apoloGetLocationMRobot(cfgNav.nombreRobot);

terminado = size(puntosVisitados,1) == numPuntos;

if terminado
    motivoParada = 'Todos los puntos visitados';
end

fprintf('\n============================================\n');
fprintf('          RESULTADO DE LA COBERTURA\n');
fprintf('============================================\n');

if terminado
    fprintf('COBERTURA COMPLETADA\n');
elseif colision
    fprintf('COBERTURA INTERRUMPIDA POR COLISION\n');
else
    fprintf('COBERTURA INCOMPLETA: %s\n', motivoParada);
end

fprintf('Puntos visitados: %d de %d\n', ...
    size(puntosVisitados,1), numPuntos);

fprintf('Pose estimada EKF: X=%.2f, Y=%.2f, theta=%.2f rad\n', ...
    Xk(1), Xk(2), Xk(3));

fprintf('Pose real Apolo: X=%.2f, Y=%.2f, yaw=%.2f rad\n', ...
    poseFinal(1), poseFinal(2), poseFinal(4));

fprintf('Iteraciones totales: %d\n', iterGlobal);

fprintf('============================================\n');

%% 8. Devolver resultados

resultado.estado = motivoParada;
resultado.terminado = terminado;
resultado.colision = colision;

resultado.poseInicial = poseInicial;
resultado.poseEstimada = Xk;
resultado.poseReal = poseFinal;

resultado.puntosSolicitados = puntosXY;
resultado.puntosVisitados = puntosVisitados;

resultado.trayectoriaEKF = trayectoriaEKF;
resultado.covarianzaFinal = Pk;

resultado.informacionRutas = informacionRutas;
resultado.iteraciones = iterGlobal;

end
