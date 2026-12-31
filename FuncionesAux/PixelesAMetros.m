function [x, y, xy] = PixelesAMetros(puntosRC, mapa, resolucion)
    if nargin < 3 || isempty(resolucion)
        if isfield(mapa, 'resolucion')
            resolucion = mapa.resolucion;
        else
            error('Debe proporcionar la resolucion o incluir mapa.resolucion.');
        end
    end

    % Columna -> X
    x = mapa.xMin + (puntosRC(:, 2) - 1) * resolucion;

    % Fila -> Y
    y = mapa.yMin + (puntosRC(:, 1) - 1) * resolucion;

    if nargout >= 3
        xy = [x, y];
    end
end