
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
cfgNav.maxIteraciones = 10000;
cfgNav.mostrarEstadoCada = 20;


% Covarianza inicial
P0 = 0.5 * eye(3);

fprintf('\\n============================================\\n');
fprintf('       NAVEGACION A* + EKF DE MARVIN\\n');
fprintf('       Visualizacion en el simulador Apolo\\n');
fprintf('============================================\\n');

%% 2. Cargar mapa y balizas
fprintf('\\n[1/5] Leyendo mapa y construyendo ocupacion...\\n');

mapa = LeerMapaApolo(cfgNav.nombreMapa);
[ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa);
balizasMapa = construirMapaBalizas();


%% 3. Inicializar EKF
fprintf('\\n[2/5] Inicializando pose y odometria...\\n');

apoloUpdate();

poseInicial = apoloGetLocationMRobot(cfgNav.nombreRobot);
odoPrev = apoloGetOdometry(cfgNav.nombreRobot);

% Inicializacion usando la pose actual de Apolo.
Xk = [poseInicial(1); poseInicial(2); 
    normalizarAngulo(poseInicial(4))];

Pk = P0;

fprintf('Pose inicial: X=%.2f m, Y=%.2f m, theta=%.2f rad\\n', Xk);


%% 4. Pedir destino y planificar
objetivoXY = input('\\nIntroduce el destino como [x y] en metros: ');

if ~isnumeric(objetivoXY) || numel(objetivoXY) ~= 2 || ...
        any(~isfinite(objetivoXY))
    error('El destino debe ser un vector numerico [x y].');
end

objetivoXY = reshape(objetivoXY,1,2);

fprintf('\n[3/5] Calculando ruta con A*...\n');

[caminoXY, info] = PlanificadorAStar(ocupacionInflada, Xk(1:2)', objetivoXY, mapa, resolucion);

encontrado = isfield(info, 'encontrado') && info.encontrado && ~isempty(caminoXY);

PlotAstar(mapa, ocupacion, Xk(1:2)', objetivoXY, caminoXY, encontrado);

if ~isfield(info,'encontrado') || ~info.encontrado || isempty(caminoXY)
    fprintf('No se ha encontrado una ruta hasta [%.2f, %.2f].\\n', ...
        objetivoXY(1),objetivoXY(2));

    fprintf('Comprueba que el destino esta dentro del mapa y en una celda libre.\\n');
    return;
end

fprintf('Ruta encontrada: %.2f m, %d puntos.\\n', ...
    info.distancia,size(caminoXY,1));


%% 5. Navegacion con EKF y seguimiento de A*
fprintf('\\n[4/5] Iniciando movimiento de Marvin en Apolo...\\n');

terminado = false;
colision = false;
motivoParada = 'maximo de iteraciones alcanzado';

try
    for iter = 1:cfgNav.maxIteraciones

        % Leer odometria y observaciones de balizas
        % proporcionadas por el laser.
        apoloUpdate();

        odoCurr = apoloGetOdometry(cfgNav.nombreRobot);
        lm = apoloGetLaserLandMarks(cfgNav.nombreLaser);

        % Actualizar el estado y la covarianza
        % del filtro de Kalman extendido (EKF).
        [Xk, Pk, odoPrev] = EKF(Xk, Pk, odoPrev, odoCurr, ...
            lm, balizasMapa, alpha_d, alpha_th, ...
            R_dist, R_ang);

        % El control se basa en la estimacion
        % de posicion y orientacion proporcionada por el EKF.
        posicionEKF = Xk(1:2)';
        thetaEKF = Xk(3);

        errorDestino = norm(objetivoXY-posicionEKF);

        if errorDestino <= cfgNav.radioLlegada
            terminado = true;
            motivoParada = 'destino alcanzado segun EKF';
            break;
        end

        % Controlador Provisional para esta Prueba
        [v,omega,estado] = calcularControlRuta( ...
            posicionEKF,thetaEKF,caminoXY,objetivoXY,cfgNav);

        % Enviar una orden de movimiento corta al simulador.
        movimientoCorrecto = apoloMoveMRobot( cfgNav.nombreRobot,[v,omega],cfgNav.dt);

        apoloUpdate();
        pause(0.01);

        if ~movimientoCorrecto
            colision = true;
            motivoParada = 'Apolo ha indicado colision o falta de suelo';

            fprintf('\\nMovimiento interrumpido: %s.\\n',motivoParada);
            break;
        end

        % Mostrar informacion textual opcional en la consola.
        % No se crean figuras durante la navegacion.
        if mod(iter,cfgNav.mostrarEstadoCada) == 0
            sigmaXY = sqrt(max(eig(Pk(1:2,1:2))));

            fprintf(['Iteracion %d | %s | EKF [%.2f, %.2f] | ' ...
                'Error destino %.2f m | sigma_xy %.3f m\\n'], ...
                iter,estado,Xk(1),Xk(2),errorDestino,sigmaXY);
        end
    end

    % Detener el robot siempre que se salga normalmente del bucle.
    apoloMoveMRobot(cfgNav.nombreRobot,[0,0],cfgNav.dt);
    apoloUpdate();

catch ME

    % Parada de seguridad ante cualquier error.
    try
        apoloMoveMRobot(cfgNav.nombreRobot,[0,0],cfgNav.dt);
        apoloUpdate();
    catch
    end

    rethrow(ME);
end


%% Resumen
poseFinal = apoloGetLocationMRobot(cfgNav.nombreRobot);

fprintf('\\n============================================\\n');

if terminado
    fprintf('OBJETIVO ALCANZADO\\n');
elseif colision
    fprintf('NAVEGACION INTERRUMPIDA POR APOLO\\n');
else
    fprintf('NAVEGACION FINALIZADA: %s\\n',motivoParada);
end

fprintf('Pose estimada EKF: X=%.2f m, Y=%.2f m, theta=%.2f rad\\n',Xk);
fprintf('Pose real Apolo:   X=%.2f m, Y=%.2f m, yaw=%.2f rad\\n', ...
    poseFinal(1),poseFinal(2),poseFinal(4));

fprintf('Distancia EKF al destino: %.2f m\\n',norm(objetivoXY-Xk(1:2)'));

fprintf('============================================\\n');
