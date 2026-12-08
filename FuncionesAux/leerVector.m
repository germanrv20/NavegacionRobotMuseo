function vertices = leerVector(texto)
% Extrae grupos {x,y,z} de un texto XML.

texto = char(texto);

grupos = regexp(texto, ...
    '\{([^}]*)\}', 'tokens');

vertices = zeros(numel(grupos),3);

for i = 1:numel(grupos)

    valores = sscanf(grupos{i}{1}, '%f,%f,%f');

    if numel(valores) ~= 3
        error('Formato de coordenadas no valido.');
    end

    vertices(i,:) = valores';

end

end