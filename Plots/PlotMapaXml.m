function fig = PlotMapaXml(mapa, numCaras)

if nargin < 2 || isempty(numCaras)
    numCaras = numel(mapa.caras);
end

fig = figure;
hold on;
axis equal;
grid on;

for k = 1:numCaras
    vertices = mapa.caras(k).verticesGlobales;

    % Proyectar las caras sobre el plano XY
    x = vertices(:, 1);
    y = vertices(:, 2);

    % Representar las caras con area proyectada
    if numel(x) >= 3 && abs(polyarea(x, y)) > 1e-6
        fill(x, y, mapa.caras(k).color, ...
            'EdgeColor', 'k', ...
            'LineWidth', 0.3);
    end
end

hold off;
xlabel('X (m)');
ylabel('Y (m)');
title('Representacion 2D de las caras (plano XY)');
end