function mapa = LeerMapaApolo(nombreArchivo)
%% 1. Leer archivo XML

if ~isfile(nombreArchivo)
    error('No se encuentra el archivo: %s', nombreArchivo);
end

documento = xmlread(nombreArchivo);

%% 2. Buscar el FaceSetPart

faceSet = documento.getElementsByTagName('FaceSetPart');

if faceSet.getLength == 0
    error('No se ha encontrado FaceSetPart en el XML.');
end

%% 3. Obtener las caras

carasXML = faceSet.item(0).getElementsByTagName('face');

numCaras = carasXML.getLength;

mapa.caras = struct( ...
    'verticesLocales', {}, ...
    'verticesGlobales', {}, ...
    'posicion', {}, ...
    'orientacion', {}, ...
    'color', {});

%% 4. Procesar cada cara

for k = 1:numCaras

    cara = carasXML.item(k-1);

    % Vértices locales
    nodoVertices = cara.getElementsByTagName('vertex');

    vertices = leerVector(nodoVertices.item(0).getTextContent());

    % Posición global
    nodoPosicion = cara.getElementsByTagName('position');

    if nodoPosicion.getLength > 0
        posicion = leerVector(nodoPosicion.item(0).getTextContent());
    else
        posicion = [0 0 0];
    end

    % Orientación
    nodoOrientacion = cara.getElementsByTagName('orientation');

    if nodoOrientacion.getLength > 0
        orientacion = leerVector(nodoOrientacion.item(0).getTextContent());
    else
        orientacion = [0 0 0];
    end

    % Color
    nodoColor = cara.getElementsByTagName('colour');

    if nodoColor.getLength > 0
        colorNodo = nodoColor.item(0);

        color = [
            str2double(char(colorNodo.getAttribute('r')))
            str2double(char(colorNodo.getAttribute('g')))
            str2double(char(colorNodo.getAttribute('b')))
        ]';
    else
        color = [0.5 0.5 0.5];
    end

    % Transformación de coordenadas locales a globales
    R = rotacionEuler(orientacion);

    verticesGlobales = (R * vertices')' + posicion;

    % Guardar información
    mapa.caras(k).verticesLocales = vertices;
    mapa.caras(k).verticesGlobales = verticesGlobales;
    mapa.caras(k).posicion = posicion;
    mapa.caras(k).orientacion = orientacion;
    mapa.caras(k).color = color;

end

%% 5. Guardar contorno principal

% En este formato, la primera cara suele contener el contorno
% general del escenario expresado directamente en coordenadas globales.

mapa.limite = mapa.caras(1).verticesGlobales;

%% 6. Calcular dimensiones a partir de la geometría

todosVertices = [];

for k = 1:numCaras
    todosVertices = [
        todosVertices
        mapa.caras(k).verticesGlobales
    ];
end

mapa.xMin = min(todosVertices(:,1));
mapa.xMax = max(todosVertices(:,1));

mapa.yMin = min(todosVertices(:,2));
mapa.yMax = max(todosVertices(:,2));

mapa.ancho = mapa.xMax - mapa.xMin;
mapa.alto = mapa.yMax - mapa.yMin;

%% 7. Mostrar información

fprintf('\nMAPA LEIDO CORRECTAMENTE\n');
fprintf('Numero de caras: %d\n', numCaras);

fprintf('Limites X: %.2f - %.2f m\n', ...
    mapa.xMin, mapa.xMax);

fprintf('Limites Y: %.2f - %.2f m\n', ...
    mapa.yMin, mapa.yMax);

fprintf('Ancho: %.2f m\n', mapa.ancho);
fprintf('Alto: %.2f m\n', mapa.alto);

