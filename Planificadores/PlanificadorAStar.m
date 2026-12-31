function [caminoXY, info] = PlanificadorAStar( ...
    ocupacion, inicioXY, objetivoXY, mapa, resolucion)
clc;

%% 1. Inicializar variables

[numFilas, numColumnas] = size(ocupacion);

% Convertir el mapa a logico
ocupacion = logical(ocupacion);

% Comprobar que inicio y objetivo tienen dos coordenadas
if numel(inicioXY) ~= 2 || numel(objetivoXY) ~= 2
    error('El inicio y el objetivo deben tener formato [x y].');
end

%% 2. Convertir coordenadas del mundo a indices

% Posicion inicial
[colInicio, filaInicio] = MetrosAPixeles(inicioXY, mapa, resolucion);

% Posicion objetivo
[colObjetivo, filaObjetivo] = MetrosAPixeles(objetivoXY, mapa, resolucion);

% Comprobar que ambos puntos estan dentro del mapa
if filaInicio < 1 || filaInicio > numFilas || ...
   colInicio < 1 || colInicio > numColumnas

    error('La posicion inicial esta fuera del mapa.');

end

if filaObjetivo < 1 || filaObjetivo > numFilas || ...
   colObjetivo < 1 || colObjetivo > numColumnas

    error('La posicion objetivo esta fuera del mapa.');

end

% Comprobar que inicio y objetivo son transitables
if ocupacion(filaInicio,colInicio)
    error('La posicion inicial esta ocupada. Prueba otra posicion.');
end

if ocupacion(filaObjetivo,colObjetivo)
    error('La posicion objetivo esta ocupada. Prueba otra posicion.');
end

%% 3. Definir los movimientos posibles

% Cada fila representa un desplazamiento [deltaFila deltaColumna]
movimientos = [
    -1  0
     1  0
     0 -1
     0  1
    -1 -1
    -1  1
     1 -1
     1  1
];

% Costes de los movimientos
costes = [
    1
    1
    1
    1
    sqrt(2)
    sqrt(2)
    sqrt(2)
    sqrt(2)
];

%% 4. Crear matrices de trabajo

% Coste real desde el inicio
gScore = inf(numFilas,numColumnas);

% Coste estimado total
fScore = inf(numFilas,numColumnas);

% Conjunto de celdas pendientes de explorar
abiertos = false(numFilas,numColumnas);

% Conjunto de celdas ya exploradas
cerrados = false(numFilas,numColumnas);

% Almacenar el padre de cada celda
padreFila = zeros(numFilas,numColumnas);
padreColumna = zeros(numFilas,numColumnas);

% Inicializar la celda de inicio
gScore(filaInicio,colInicio) = 0;

fScore(filaInicio,colInicio) = hypot( ...
    filaObjetivo-filaInicio, ...
    colObjetivo-colInicio);

abiertos(filaInicio,colInicio) = true;

%% 5. Ejecutar el algoritmo A*

encontrado = false;
iteraciones = 0;

while any(abiertos(:))

    iteraciones = iteraciones + 1;

    % Buscar la celda abierta con menor coste f
    indicesAbiertos = find(abiertos);

    [~,indiceMinimo] = min(fScore(indicesAbiertos));

    indiceActual = indicesAbiertos(indiceMinimo);

    [filaActual,columnaActual] = ind2sub(size(ocupacion),indiceActual);

    % Comprobar si hemos llegado al objetivo
    if filaActual == filaObjetivo && columnaActual == colObjetivo

        encontrado = true;
        break;

    end

    % Pasar la celda actual a cerrados
    abiertos(filaActual,columnaActual) = false;
    cerrados(filaActual,columnaActual) = true;

    %% 6. Explorar los ocho vecinos

    for k = 1:size(movimientos,1)

        % Coordenadas del vecino
        nuevaFila = filaActual + movimientos(k,1);
        nuevaColumna = columnaActual + movimientos(k,2);

        % Comprobar limites del mapa
        if nuevaFila < 1 || nuevaFila > numFilas || ...
           nuevaColumna < 1 || nuevaColumna > numColumnas

            continue;

        end

        % No atravesar obstaculos
        if ocupacion(nuevaFila,nuevaColumna)
            continue;
        end

        % No volver a visitar celdas cerradas
        if cerrados(nuevaFila,nuevaColumna)
            continue;
        end

      

        %% 7. Calcular el coste del nuevo camino

        costeTentativo = gScore(filaActual,columnaActual) + costes(k);

        % Comprobar si hemos encontrado un camino mejor
        if costeTentativo < gScore(nuevaFila,nuevaColumna)

            % Guardar el padre
            padreFila(nuevaFila,nuevaColumna) = filaActual;
            padreColumna(nuevaFila,nuevaColumna) = columnaActual;

            % Actualizar coste real
            gScore(nuevaFila,nuevaColumna) = costeTentativo;

            % Calcular heuristica euclidea
            h = hypot(filaObjetivo-nuevaFila, colObjetivo-nuevaColumna);

            % Actualizar coste total
            fScore(nuevaFila,nuevaColumna) =  costeTentativo + h;

            % Añadir a celdas pendientes
            abiertos(nuevaFila,nuevaColumna) = true;

        end

    end

end

%% 8. Reconstruir el camino

caminoRC = [];
caminoXY = [];

if encontrado

    % Empezar desde el objetivo
    filaActual = filaObjetivo;
    columnaActual = colObjetivo;

    caminoRC = [filaActual,columnaActual];

    % Retroceder siguiendo los padres hasta el inicio
    while filaActual ~= filaInicio || columnaActual ~= colInicio

        filaAnterior = padreFila(filaActual,columnaActual);
        columnaAnterior = padreColumna(filaActual,columnaActual);

        % Comprobar que existe un padre
        if filaAnterior == 0 || columnaAnterior == 0

            error('No se ha podido reconstruir el camino.');

        end

        filaActual = filaAnterior;
        columnaActual = columnaAnterior;

        caminoRC = [
            filaActual,columnaActual
            caminoRC
        ];

    end

    %% 9. Convertir el camino a coordenadas del mundo

    [x, y] = PixelesAMetros(caminoRC, mapa, resolucion);

    caminoXY = [x, y];

    fprintf('\nCAMINO ENCONTRADO CON A*\n');

    fprintf('Numero de celdas del camino: %d\n', ...
        size(caminoRC,1));

    fprintf('Coste del camino: %.2f celdas\n', ...
        gScore(filaObjetivo,colObjetivo));

    fprintf('Distancia aproximada: %.2f m\n', ...
        gScore(filaObjetivo,colObjetivo)*resolucion);

else

    fprintf('\nNO SE HA ENCONTRADO NINGUN CAMINO.\n');

end

%% 10. Guardar informacion de la busqueda

info.encontrado = encontrado;
info.iteraciones = iteraciones;

if encontrado
    info.coste = gScore(filaObjetivo,colObjetivo);
    info.distancia = info.coste*resolucion;
else
    info.coste = inf;
    info.distancia = inf;
end

