
load('parametros_calibracion.mat');

clc;

%% 1. Configuracion
cfgNav.nombreMapa = 'MapaMuseo.xml';
cfgNav.nombreRobot = 'Marvin';
cfgNav.nombreLaser = 'LMS100';

cfgNav.dt = 0.10;
cfgNav.velocidadLineal = 0.16;
cfgNav.velocidadAngularMax = 0.55;
cfgNav.KpAngular = 1.8;
cfgNav.umbralGiro = 0.65;
cfgNav.radioLlegada = 0.15;
cfgNav.distanciaLookAhead = 0.30;
cfgNav.maxIteraciones = 100000;
cfgNav.mostrarEstadoCada = 20;

% Covarianza inicial
P0 = 0.5 * eye(3);

fprintf('\n============================================\n');
fprintf('       TEST DE NAVEGACION A* + EKF\n');
fprintf('============================================\n');


%% 2. Cargar mapa y balizas
fprintf('\nLeyendo mapa y construyendo ocupacion...\n');

mapa = LeerMapaApolo(cfgNav.nombreMapa);

[ocupacion, ocupacionInflada, resolucion] = ...
    CrearMapaNavegacion(mapa);

balizasMapa = construirMapaBalizas();


%% 3. Inicializar EKF
fprintf('\nInicializando pose y odometria...\n');

apoloUpdate();

poseInicial = apoloGetLocationMRobot(cfgNav.nombreRobot);
odoPrev = apoloGetOdometry(cfgNav.nombreRobot);

% Inicializacion usando la pose actual de Apolo.
Xk = [poseInicial(1);
      poseInicial(2);
      normalizarAngulo(poseInicial(4))];

Pk = P0;

fprintf('Pose inicial: X=%.2f m, Y=%.2f m, theta=%.2f rad\n', Xk);


%% 4. Pedir destino y planificar
objetivoXY = input('\nIntroduce el destino como [x y] en metros: ');

if ~isnumeric(objetivoXY) || numel(objetivoXY) ~= 2 || ...
        any(~isfinite(objetivoXY))
    error('El destino debe ser un vector numerico [x y].');
end

objetivoXY = reshape(objetivoXY, 1, 2);

fprintf('\nCalculando ruta con A*...\n');

[caminoXY, info] = PlanificadorAStar( ...
    ocupacionInflada, Xk(1:2)', objetivoXY, mapa, resolucion);

encontrado = isfield(info, 'encontrado') && ...
    info.encontrado && ~isempty(caminoXY);

PlotAstar(mapa, ocupacion, Xk(1:2)', ...
    objetivoXY, caminoXY, encontrado);

if ~encontrado
    fprintf('No se ha encontrado una ruta.\n');
    return;
end

fprintf('Ruta encontrada: %.2f m, %d puntos.\n', ...
    info.distancia, size(caminoXY, 1));


%% 5. Inicializar registro de datos

% Trayectoria real obtenida directamente de Apolo.
trayectoriaReal = [];

% Trayectoria estimada mediante el EKF.
trayectoriaEKF = [];

% Orientaciones reales y estimadas.
orientacionReal = [];
orientacionEKF = [];

% Tiempo de cada muestra.
tiempoSimulado = [];
tiempoEjecucion = [];

% Velocidades ordenadas al controlador.
velocidadLineal = [];
velocidadAngular = [];

% Error de posicion entre Apolo y EKF.
errorEKF = [];

% Distancia de cada posicion real a la ruta A*.
errorRuta = [];


%% 6. Navegacion con EKF y seguimiento de A*

fprintf('\nIniciando movimiento de Marvin en Apolo...\n');

terminado = false;
colision = false;
motivoParada = 'maximo de iteraciones alcanzado';

% Medir el tiempo total de ejecucion.
tic;

try

    for iter = 1:cfgNav.maxIteraciones

        apoloUpdate();

        % Leer odometria y observaciones de balizas.
        odoCurr = apoloGetOdometry(cfgNav.nombreRobot);
        lm = apoloGetLaserLandMarks(cfgNav.nombreLaser);

        % Actualizar el EKF.
        [Xk, Pk, odoPrev] = EKF(Xk, Pk, odoPrev, odoCurr, ...
            lm, balizasMapa, alpha_d, alpha_th, ...
            R_dist, R_ang);

        % Posicion y orientacion estimadas.
        posicionEKF = Xk(1:2)';
        thetaEKF = Xk(3);

        % Obtener la posicion real del robot en Apolo.
        poseReal = apoloGetLocationMRobot(cfgNav.nombreRobot);

        posicionReal = poseReal(1:2);
        thetaReal = poseReal(4);

        % Registrar las trayectorias.
        trayectoriaReal(end+1,:) = posicionReal;
        trayectoriaEKF(end+1,:) = posicionEKF;

        orientacionReal(end+1,1) = thetaReal;
        orientacionEKF(end+1,1) = thetaEKF;

        % Registrar tiempos.
        tiempoSimulado(end+1,1) = (iter-1)*cfgNav.dt;
        tiempoEjecucion(end+1,1) = toc;

        % Calcular error de localizacion del EKF.
        errorEKF(end+1,1) = norm(posicionReal-posicionEKF);

        % Calcular distancia de la posicion real a la ruta A*.
        errorRuta(end+1,1) = distanciaPuntoRuta( ...
            posicionReal, caminoXY);

        % Comprobar si se ha alcanzado el destino.
        errorDestino = norm(objetivoXY-posicionEKF);

        if errorDestino <= cfgNav.radioLlegada
            terminado = true;
            motivoParada = 'destino alcanzado segun EKF';
            break;
        end

        % Calcular velocidades mediante el controlador.
        [v, omega] = ControladorLookaHead( ...
            posicionEKF, thetaEKF, caminoXY, objetivoXY, cfgNav);

        % Registrar velocidades.
        velocidadLineal(end+1,1) = v;
        velocidadAngular(end+1,1) = omega;

        % Enviar orden de movimiento a Apolo.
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

        % Mostrar informacion periodicamente.
        if mod(iter,cfgNav.mostrarEstadoCada) == 0

            fprintf(['Iteracion %d | Real [%.2f, %.2f] | ' ...
                'EKF [%.2f, %.2f] | Error ruta %.3f m\n'], ...
                iter, posicionReal(1), posicionReal(2), ...
                posicionEKF(1), posicionEKF(2), errorRuta(end));

        end

    end

    % Detener el robot.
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


%% 7. Obtener posicion final
poseFinal = apoloGetLocationMRobot(cfgNav.nombreRobot);

posicionFinalReal = poseFinal(1:2);

% Incluir la posicion final real en la trayectoria.
% Puede corresponder al ultimo movimiento ejecutado.
trayectoriaReal(end+1,:) = posicionFinalReal;

% Calcular error final respecto al destino.
errorFinalReal = norm(posicionFinalReal-objetivoXY);

% Distancia recorrida realmente.
diferencias = diff(trayectoriaReal);

distanciaReal = sum(hypot(diferencias(:,1), diferencias(:,2)));

% Distancia de la trayectoria real a la ruta A*.
errorRutaFinal = distanciaPuntoRuta(posicionFinalReal, caminoXY);

errorRuta(end+1,1) = errorRutaFinal;


%% 8. Calcular metricas

% Error medio respecto a la ruta A*.
errorMedioRuta = mean(errorRuta);

% Error RMS respecto a la ruta A*.
errorRMSRuta = sqrt(mean(errorRuta.^2));

% Maxima desviacion respecto a A*.
errorMaxRuta = max(errorRuta);

% Error RMS entre posicion real y estimacion EKF.
errorRMSEKF = sqrt(mean(errorEKF.^2));

% Error medio de localizacion.
errorMedioEKF = mean(errorEKF);

% Error maximo de localizacion.
errorMaxEKF = max(errorEKF);

% Error angular EKF.
errorAngularEKF = atan2( ...
    sin(orientacionReal-orientacionEKF), ...
    cos(orientacionReal-orientacionEKF));

errorRMSAngular = sqrt(mean(errorAngularEKF.^2));

% Tiempo total.
tiempoTotal = toc;


%% 9. Mostrar resultados

fprintf('\n============================================\n');
fprintf('          RESULTADOS DE NAVEGACION\n');
fprintf('============================================\n');

if terminado
    fprintf('Estado: OBJETIVO ALCANZADO\n');
elseif colision
    fprintf('Estado: COLISION O MOVIMIENTO INTERRUMPIDO\n');
else
    fprintf('Estado: %s\n', motivoParada);
end

fprintf('\n--- RESULTADOS DE LA RUTA A* ---\n');

fprintf('Distancia planificada A*: %.3f m\n', info.distancia);
fprintf('Distancia real recorrida: %.3f m\n', distanciaReal);

fprintf('Error medio respecto A*:  %.3f m\n', errorMedioRuta);
fprintf('Error RMS respecto A*:    %.3f m\n', errorRMSRuta);
fprintf('Error maximo respecto A*: %.3f m\n', errorMaxRuta);

fprintf('\n--- RESULTADOS DEL EKF ---\n');

fprintf('Error medio de posicion:  %.3f m\n', errorMedioEKF);
fprintf('Error RMS de posicion:    %.3f m\n', errorRMSEKF);
fprintf('Error maximo de posicion: %.3f m\n', errorMaxEKF);

fprintf('Error RMS angular:        %.3f rad\n', errorRMSAngular);

fprintf('\n--- RESULTADO FINAL ---\n');

fprintf('Destino:       [%.2f, %.2f]\n', objetivoXY);
fprintf('Posicion real: [%.2f, %.2f]\n', posicionFinalReal);
fprintf('Error final:   %.3f m\n', errorFinalReal);

fprintf('Tiempo de ejecucion: %.2f s\n', tiempoTotal);
fprintf('Iteraciones: %d\n', numel(tiempoSimulado));

fprintf('============================================\n');


%% 10. Grafica de trayectorias

figure('Name','Comparacion de trayectorias');

hold on;
grid on;
axis equal;

plot(caminoXY(:,1), caminoXY(:,2), ...
    'b--', 'LineWidth', 2);

plot(trayectoriaReal(:,1), trayectoriaReal(:,2), ...
    'r-', 'LineWidth', 1.8);

plot(trayectoriaEKF(:,1), trayectoriaEKF(:,2), ...
    'g-', 'LineWidth', 1.5);

plot(trayectoriaReal(1,1), trayectoriaReal(1,2), ...
    'ko', 'MarkerFaceColor','g', 'MarkerSize',8);

plot(posicionFinalReal(1), posicionFinalReal(2), ...
    'ks', 'MarkerFaceColor','r', 'MarkerSize',8);

plot(objetivoXY(1), objetivoXY(2), ...
    'p', 'MarkerFaceColor','y', 'MarkerSize',12);

xlabel('X (m)');
ylabel('Y (m)');

title('Ruta A* frente a trayectoria real y estimada');

legend('Ruta A*','Trayectoria real Apolo', ...
    'Trayectoria EKF','Inicio','Final real','Destino', ...
    'Location','best');


%% 11. Grafica de error respecto a A*

figure('Name','Error respecto a la ruta A*');

plot(tiempoSimulado, errorRuta(1:numel(tiempoSimulado)), ...
    'b-', 'LineWidth',1.5);

hold on;
grid on;

yline(errorRMSRuta, 'r--', 'Error RMS');

xlabel('Tiempo simulado (s)');
ylabel('Distancia a la ruta A* (m)');

title('Desviacion de Marvin respecto a la ruta planificada');


%% 12. Grafica del error de localizacion EKF

figure('Name','Error de localizacion EKF');

plot(tiempoSimulado, errorEKF, ...
    'b-', 'LineWidth',1.5);

hold on;
grid on;

yline(errorRMSEKF, 'r--', 'Error RMS');

xlabel('Tiempo simulado (s)');
ylabel('Error de posicion (m)');

title('Error entre posicion real y estimacion EKF');


%% 13. Grafica de velocidades

figure('Name','Velocidades del robot');

subplot(2,1,1);

plot(tiempoSimulado(1:numel(velocidadLineal)), ...
    velocidadLineal, 'b-', 'LineWidth',1.5);

grid on;
xlabel('Tiempo simulado (s)');
ylabel('v (m/s)');
title('Velocidad lineal');

subplot(2,1,2);

plot(tiempoSimulado(1:numel(velocidadAngular)), ...
    velocidadAngular, 'r-', 'LineWidth',1.5);

grid on;
xlabel('Tiempo simulado (s)');
ylabel('\omega (rad/s)');
title('Velocidad angular');


%% 14. Guardar resultados

resultados.caminoAStar = caminoXY;
resultados.trayectoriaReal = trayectoriaReal;
resultados.trayectoriaEKF = trayectoriaEKF;

resultados.tiempoSimulado = tiempoSimulado;
resultados.tiempoEjecucion = tiempoEjecucion;

resultados.errorRuta = errorRuta;
resultados.errorEKF = errorEKF;
resultados.errorAngularEKF = errorAngularEKF;

resultados.velocidadLineal = velocidadLineal;
resultados.velocidadAngular = velocidadAngular;

resultados.objetivo = objetivoXY;
resultados.posicionFinalReal = posicionFinalReal;

resultados.errorMedioRuta = errorMedioRuta;
resultados.errorRMSRuta = errorRMSRuta;
resultados.errorMaxRuta = errorMaxRuta;

resultados.errorRMSEKF = errorRMSEKF;
resultados.errorMedioEKF = errorMedioEKF;
resultados.errorMaxEKF = errorMaxEKF;

resultados.errorRMSAngular = errorRMSAngular;
resultados.distanciaReal = distanciaReal;
resultados.distanciaAStar = info.distancia;
resultados.errorFinalReal = errorFinalReal;
resultados.tiempoTotal = tiempoTotal;

save('resultados_test_navegacion.mat','resultados');

fprintf('\nResultados guardados en resultados_test_navegacion.mat\n');


%% FUNCION AUXILIAR
function dMin = distanciaPuntoRuta(punto, ruta)

    % Distancia minima entre un punto y los segmentos de una ruta.
    % Se utiliza la proyeccion sobre cada segmento.

    if size(ruta,1) == 1
        dMin = hypot(punto(1)-ruta(1,1), ...
                     punto(2)-ruta(1,2));
        return;
    end

    dMin = inf;

    for k = 1:size(ruta,1)-1

        A = ruta(k,:);
        B = ruta(k+1,:);

        AB = B-A;
        AP = punto-A;

        longitud2 = dot(AB,AB);

        if longitud2 < 1e-12
            proyeccion = A;
        else
            t = dot(AP,AB)/longitud2;
            t = max(0,min(1,t));

            proyeccion = A+t*AB;
        end

        d = hypot(punto(1)-proyeccion(1), ...
                  punto(2)-proyeccion(2));

        dMin = min(dMin,d);

    end

end
