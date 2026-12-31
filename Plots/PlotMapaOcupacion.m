function fig = PlotMapaOcupacion(mapa, gridMapa, titulo)
    if nargin < 3 || isempty(titulo)
        titulo = 'Mapa de ocupacion';
    end

    fig = figure;
    imagesc([mapa.xMin mapa.xMax], ...
            [mapa.yMin mapa.yMax], ...
            gridMapa);
    set(gca, 'YDir', 'normal');
    axis equal;
    axis tight;
    grid on;
    colormap(gca, [1 1 1; 0 0 0]);
    xlabel('X (m)');
    ylabel('Y (m)');
    title(titulo);
end