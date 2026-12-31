function [ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa)
%% 1. Parametros del mapa

resolucion = 0.10;  % Metros por celda

ancho = mapa.xMax - mapa.xMin;
alto  = mapa.yMax - mapa.yMin;

numColumnas = round(ancho/resolucion);
numFilas = round(alto/resolucion);

% 0 = libre
% 1 = obstaculo

ocupacion = zeros(numFilas,numColumnas);


%% 2. Recorrer las caras del escenario

for k = 1:length(mapa.caras)

    vertices = mapa.caras(k).verticesGlobales;

    x = vertices(:,1);
    y = vertices(:,2);
    z = vertices(:,3);

    % Ignorar superficies horizontales ( asi ignoramos el suelo)
    alturaCara = max(z)-min(z);

    if alturaCara < 0.15
        continue;
    end

    % Convertir coordenadas del mundo a indices
    [columna, fila] = MetrosAPixeles([x, y], mapa, resolucion);

    % Limitar indices al mapa
    columna = max(1, min(numColumnas, columna));
    fila    = max(1, min(numFilas, fila));

    % Rasterizar todos los bordes de la cara
    % Incluyendo el ultimo punto con el primero

    n = length(columna);

    for j = 1:n

        siguiente = mod(j,n)+1; %para ver siguiente vertice ya que para
                                % dibujar un lado se necesitan 2
        c1 = columna(j);
        c2 = columna(siguiente);

        f1 = fila(j);
        f2 = fila(siguiente);

        numPuntos = max( abs(c2-c1),abs(f2-f1))+1;

        cc = round(linspace(c1,c2,numPuntos));
        ff = round(linspace(f1,f2,numPuntos));

        % Marcar las celdas ocupadas
        for p = 1:numPuntos

            ocupacion(ff(p),cc(p)) = 1;

        end

    end

    % Si la proyeccion tiene superficie,
    % rellenar tambien el interior

    if numel(x) >= 3

        areaXY = polyarea(x,y);

        if areaXY > 1e-4

            mascara = poly2mask( ...
                columna,fila,numFilas,numColumnas);

            ocupacion(mascara) = 1;

        end

    end

end


%% 3. Inflar obstaculos ( se infla por que sino se podria chocar con bordes)

% Radio aproximado del robot
radioRobot = 0.35;

% Margen de seguridad
margenSeguridad = 0.05;

radioInflado = radioRobot + margenSeguridad;

radioCeldas = ceil(radioInflado/resolucion);

% Elemento estructurante circular
se = strel('disk',radioCeldas,0);

ocupacionInflada = imdilate(ocupacion,se);

end
