function [caminoXY, info] = PlanificadorAStar( ...
    ocupacion, inicioXY, objetivoXY, mapa, resolucion)
% Planificador A* en rejilla 8-conectada con heuristica euclidea.

[numFilas, numColumnas] = size(ocupacion);
ocupacion = logical(ocupacion);

if numel(inicioXY) ~= 2 || numel(objetivoXY) ~= 2
    error('El inicio y el objetivo deben tener formato [x y].');
end

%% Conversion a celdas y validacion
[colInicio, filaInicio] = MetrosAPixeles(inicioXY, mapa, resolucion);
[colObjetivo, filaObjetivo] = MetrosAPixeles(objetivoXY, mapa, resolucion);

if filaInicio < 1 || filaInicio > numFilas || colInicio < 1 || colInicio > numColumnas
    error('La posicion inicial esta fuera del mapa.');
end
if filaObjetivo < 1 || filaObjetivo > numFilas || colObjetivo < 1 || colObjetivo > numColumnas
    error('La posicion objetivo esta fuera del mapa.');
end
if ocupacion(filaInicio,colInicio)
    error('La posicion inicial esta ocupada. Prueba otra posicion.');
end
if ocupacion(filaObjetivo,colObjetivo)
    error('La posicion objetivo esta ocupada. Prueba otra posicion.');
end

%% Busqueda A* (8-vecindad)
movimientos = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
costes = [1; 1; 1; 1; sqrt(2); sqrt(2); sqrt(2); sqrt(2)];

gScore = inf(numFilas,numColumnas);
fScore = inf(numFilas,numColumnas);
abiertos = false(numFilas,numColumnas);
cerrados = false(numFilas,numColumnas);
padreFila = zeros(numFilas,numColumnas);
padreColumna = zeros(numFilas,numColumnas);

gScore(filaInicio,colInicio) = 0;
fScore(filaInicio,colInicio) = hypot(filaObjetivo-filaInicio, colObjetivo-colInicio);
abiertos(filaInicio,colInicio) = true;

encontrado = false;
iteraciones = 0;

while any(abiertos(:))
    iteraciones = iteraciones + 1;

    indicesAbiertos = find(abiertos);
    [~,indiceMinimo] = min(fScore(indicesAbiertos));
    indiceActual = indicesAbiertos(indiceMinimo);
    [filaActual,columnaActual] = ind2sub(size(ocupacion),indiceActual);

    if filaActual == filaObjetivo && columnaActual == colObjetivo
        encontrado = true;
        break;
    end

    abiertos(filaActual,columnaActual) = false;
    cerrados(filaActual,columnaActual) = true;

    for k = 1:size(movimientos,1)
        nuevaFila = filaActual + movimientos(k,1);
        nuevaColumna = columnaActual + movimientos(k,2);

        if nuevaFila < 1 || nuevaFila > numFilas || ...
           nuevaColumna < 1 || nuevaColumna > numColumnas || ...
           ocupacion(nuevaFila,nuevaColumna) || cerrados(nuevaFila,nuevaColumna)
            continue;
        end

        costeTentativo = gScore(filaActual,columnaActual) + costes(k);

        if costeTentativo < gScore(nuevaFila,nuevaColumna)
            padreFila(nuevaFila,nuevaColumna) = filaActual;
            padreColumna(nuevaFila,nuevaColumna) = columnaActual;
            gScore(nuevaFila,nuevaColumna) = costeTentativo;
            h = hypot(filaObjetivo-nuevaFila, colObjetivo-nuevaColumna);
            fScore(nuevaFila,nuevaColumna) = costeTentativo + h;
            abiertos(nuevaFila,nuevaColumna) = true;
        end
    end
end

%% Reconstruccion del camino
caminoRC = [];
caminoXY = [];

if encontrado
    filaActual = filaObjetivo;
    columnaActual = colObjetivo;
    caminoRC = [filaActual,columnaActual];

    while filaActual ~= filaInicio || columnaActual ~= colInicio
        filaAnterior = padreFila(filaActual,columnaActual);
        columnaAnterior = padreColumna(filaActual,columnaActual);
        if filaAnterior == 0 || columnaAnterior == 0
            error('No se ha podido reconstruir el camino.');
        end
        filaActual = filaAnterior;
        columnaActual = columnaAnterior;
        caminoRC = [filaActual, columnaActual; caminoRC];
    end

    [x, y] = PixelesAMetros(caminoRC, mapa, resolucion);
    caminoXY = [x, y];

    fprintf('\nCAMINO ENCONTRADO CON A*\n');
    fprintf('Numero de celdas del camino: %d\n', size(caminoRC,1));
    fprintf('Coste del camino: %.2f celdas\n', gScore(filaObjetivo,colObjetivo));
    fprintf('Distancia aproximada: %.2f m\n', gScore(filaObjetivo,colObjetivo)*resolucion);
else
    fprintf('\nNO SE HA ENCONTRADO NINGUN CAMINO.\n');
end

info.encontrado = encontrado;
info.iteraciones = iteraciones;
if encontrado
    info.coste = gScore(filaObjetivo,colObjetivo);
    info.distancia = info.coste*resolucion;
else
    info.coste = inf;
    info.distancia = inf;
end

