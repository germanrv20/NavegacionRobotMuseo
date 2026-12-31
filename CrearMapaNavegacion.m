function [ocupacion, ocupacionInflada, resolucion] = CrearMapaNavegacion(mapa)
% Construye la rejilla de ocupacion (0 libre, 1 obstaculo) y su version inflada.

resolucion = 0.10;
ancho = mapa.xMax - mapa.xMin;
alto  = mapa.yMax - mapa.yMin;
numColumnas = round(ancho/resolucion);
numFilas = round(alto/resolucion);
ocupacion = zeros(numFilas,numColumnas);

%% Rasterizacion de paredes y vitrinas
for k = 1:length(mapa.caras)

    vertices = mapa.caras(k).verticesGlobales;
    x = vertices(:,1);
    y = vertices(:,2);
    z = vertices(:,3);

    % Ignorar suelo y techos; conservar paredes y tapas de vitrinas
    if max(z) < 0.15 || min(z) >= 2.0
        continue;
    end

    [columna, fila] = MetrosAPixeles([x, y], mapa, resolucion);
    columna = max(1, min(numColumnas, columna));
    fila    = max(1, min(numFilas, fila));

    n = length(columna);
    for j = 1:n
        siguiente = mod(j,n)+1;
        c1 = columna(j); c2 = columna(siguiente);
        f1 = fila(j);    f2 = fila(siguiente);
        numPuntos = max(abs(c2-c1), abs(f2-f1)) + 1;
        cc = round(linspace(c1,c2,numPuntos));
        ff = round(linspace(f1,f2,numPuntos));
        for p = 1:numPuntos
            ocupacion(ff(p),cc(p)) = 1;
        end
    end

    if numel(x) >= 3 && polyarea(x,y) > 1e-4
        mascara = poly2mask(columna, fila, numFilas, numColumnas);
        ocupacion(mascara) = 1;
    end
end

%% Inflado de seguridad (C-Space)
radioRobot = 0.35;
margenSeguridad = 0.05;
radioCeldas = ceil((radioRobot + margenSeguridad)/resolucion);
ocupacionInflada = imdilate(ocupacion, strel('disk', radioCeldas, 0));

end
