function fig = PlotAstar(mapa, ocupacion, inicioXY, objetivoXY, caminoXY, encontrado)
%PLOTASTAR Representa el mapa de ocupacion junto con inicio, objetivo y camino de A*.
%   fig = PlotAstar(mapa, ocupacion, inicioXY, objetivoXY, caminoXY, encontrado)

    if nargin < 6 || isempty(encontrado)
        encontrado = ~isempty(caminoXY);
    end

    fig = figure;

    imagesc([mapa.xMin mapa.xMax], ...
            [mapa.yMin mapa.yMax], ...
            ocupacion);

    set(gca, 'YDir', 'normal');
    axis equal;
    axis tight;
    grid on;
    colormap(gca, [1 1 1; 0 0 0]);

    hold on;

    % Representar el inicio
    plot(inicioXY(1), inicioXY(2), 'go', ...
        'MarkerSize', 10, ...
        'MarkerFaceColor', 'g');

    % Representar el objetivo
    plot(objetivoXY(1), objetivoXY(2), 'ro', ...
        'MarkerSize', 10, ...
        'MarkerFaceColor', 'r');

    % Representar el camino si existe
    if encontrado && ~isempty(caminoXY)
        plot(caminoXY(:, 1), caminoXY(:, 2), 'b-', ...
            'LineWidth', 2);
        legend('Inicio', 'Objetivo', 'Camino');
    else
        legend('Inicio', 'Objetivo');
    end

    xlabel('X (m)');
    ylabel('Y (m)');
    title('Planificacion de trayectoria mediante A*');

    hold off;
end