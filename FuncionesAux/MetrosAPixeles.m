function [col, fila, rc] = MetrosAPixeles(puntosXY, mapa, resolucion)

if nargin < 3 || isempty(resolucion)
    if isfield(mapa, 'resolucion')
        resolucion = mapa.resolucion;
    else
        error('Debe proporcionar la resolucion o incluir mapa.resolucion.');
    end
end

col  = round((puntosXY(:, 1) - mapa.xMin) / resolucion) + 1;
fila = round((puntosXY(:, 2) - mapa.yMin) / resolucion) + 1;

if nargout >= 3
    rc = [fila, col];
end
end