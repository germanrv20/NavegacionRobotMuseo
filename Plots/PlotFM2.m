function fig = PlotFM2(mapa, ocupacion, inicioXY, objetivoXY, caminoFM2, infoFM2, caminoAStar, nombresSalas)
% Visualiza FM2 (velocidad W, potencial/tramos y comparativa con A*).

if nargin < 7
    caminoAStar = [];
end
if nargin < 8
    nombresSalas = {};
end

esMultitramo = isfield(infoFM2, 'esMultitramo') && infoFM2.esMultitramo;
xLim = [mapa.xMin, mapa.xMax];
yLim = [mapa.yMin, mapa.yMax];

fig = figure('Name', 'Planificador Fast Marching Square (FM2)', ...
    'Color', 'w', 'Position', [60, 120, 1480, 500]);

%% Panel 1: Mapa de velocidades W(x,y)
ax1 = subplot(1, 3, 1);
imagesc(ax1, xLim, yLim, infoFM2.mapaVelocidad);
set(ax1, 'YDir', 'normal');
axis(ax1, 'equal'); axis(ax1, 'tight');
colormap(ax1, turbo);
cb1 = colorbar(ax1);
ylabel(cb1, 'Velocidad W(x,y) [0 - 1]');
hold(ax1, 'on');

if esMultitramo && isfield(infoFM2, 'waypoints')
    wps = infoFM2.waypoints;
    plot(ax1, wps(:,1), wps(:,2), 'wo', 'MarkerSize', 7, ...
        'MarkerFaceColor', [0.15 0.9 0.25], 'LineWidth', 1.1);
    for k = 1:size(wps,1)-1
        if k <= numel(nombresSalas)
            etiq = nombresSalas{k};
        else
            etiq = sprintf('%d', k);
        end
        text(ax1, wps(k,1) + 0.35, wps(k,2) + 0.45, etiq, ...
            'Color', 'w', 'FontWeight', 'bold', 'FontSize', 8, ...
            'BackgroundColor', [0 0 0 0.45], 'Margin', 1);
    end
else
    plot(ax1, inicioXY(1), inicioXY(2), 'wo', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.1 0.85 0.2], 'LineWidth', 1.2);
    plot(ax1, objetivoXY(end,1), objetivoXY(end,2), 'wp', 'MarkerSize', 12, ...
        'MarkerFaceColor', [0.95 0.15 0.15], 'LineWidth', 1.2);
end

xlabel(ax1, 'X (m)');
ylabel(ax1, 'Y (m)');
title(ax1, 'Fase 1: Mapa de Velocidades W(x,y)');
grid(ax1, 'on');
hold(ax1, 'off');

%% Panel 2: Potencial T2 o recorrido por tramos
ax2 = subplot(1, 3, 2);

if esMultitramo
    imagesc(ax2, xLim, yLim, ocupacion);
    set(ax2, 'YDir', 'normal');
    axis(ax2, 'equal'); axis(ax2, 'tight');
    colormap(ax2, [1 1 1; 0.15 0.15 0.18]);
    hold(ax2, 'on');

    if infoFM2.encontrado && ~isempty(caminoFM2) && isfield(infoFM2, 'tramos')
        nT = numel(infoFM2.tramos);
        colores = turbo(nT);
        for t = 1:nT
            i1 = infoFM2.tramos(t).idxInicio;
            i2 = infoFM2.tramos(t).idxFin;
            if i1 >= 1 && i2 <= size(caminoFM2, 1) && i2 > i1
                seg = caminoFM2(i1:i2, :);
                plot(ax2, seg(:,1), seg(:,2), '-', ...
                    'Color', colores(t,:), 'LineWidth', 2.4);
                mid = max(2, round(size(seg, 1) * 0.5));
                dSeg = seg(mid, :) - seg(max(1, mid - 3), :);
                nSeg = hypot(dSeg(1), dSeg(2));
                if nSeg > 1e-6
                    quiver(ax2, seg(mid,1), seg(mid,2), ...
                        0.8 * dSeg(1)/nSeg, 0.8 * dSeg(2)/nSeg, 0, ...
                        'Color', colores(t,:), 'LineWidth', 1.8, 'MaxHeadSize', 1.2);
                end
            end
        end
    end

    wps = infoFM2.waypoints;
    plot(ax2, wps(1,1), wps(1,2), 'ko', 'MarkerSize', 9, ...
        'MarkerFaceColor', [0.1 0.85 0.2]);
    for k = 2:size(wps,1)-1
        plot(ax2, wps(k,1), wps(k,2), 'ko', 'MarkerSize', 7, ...
            'MarkerFaceColor', [1.0 0.8 0.1]);
    end
    for k = 1:size(wps,1)-1
        if k <= numel(nombresSalas)
            etiq = sprintf('%d:%s', k, nombresSalas{k});
        else
            etiq = sprintf('%d', k);
        end
        text(ax2, wps(k,1) + 0.3, wps(k,2) + 0.5, etiq, ...
            'Color', 'k', 'FontWeight', 'bold', 'FontSize', 7.5, ...
            'BackgroundColor', [1 1 1 0.85], 'Margin', 1);
    end

    xlabel(ax2, 'X (m)');
    ylabel(ax2, 'Y (m)');
    title(ax2, 'Tour FM^2 por las 9 Salas (por tramos)');
    grid(ax2, 'on');
    hold(ax2, 'off');
else
    Tvis = infoFM2.mapaPotencial;
    finitos = isfinite(Tvis);
    if any(finitos(:))
        tMax = max(Tvis(finitos));
        Tplot = Tvis;
        Tplot(~finitos) = NaN;
    else
        tMax = 1;
        Tplot = nan(size(Tvis));
    end

    hImg = imagesc(ax2, xLim, yLim, Tplot);
    set(hImg, 'AlphaData', double(finitos));
    set(ax2, 'Color', [0.12 0.12 0.14], 'YDir', 'normal');
    axis(ax2, 'equal'); axis(ax2, 'tight');
    colormap(ax2, parula);
    cb2 = colorbar(ax2);
    ylabel(cb2, 'Tiempo de llegada T_2(x,y)');
    hold(ax2, 'on');

    if any(finitos(:)) && tMax > 0
        [nF, nC] = size(Tplot);
        xGrid = linspace(mapa.xMin, mapa.xMax, nC);
        yGrid = linspace(mapa.yMin, mapa.yMax, nF);
        niveles = linspace(0, tMax, 22);
        contour(ax2, xGrid, yGrid, Tplot, niveles, ...
            'LineColor', [1 1 1], 'LineWidth', 0.5);
    end

    if infoFM2.encontrado && ~isempty(caminoFM2)
        plot(ax2, caminoFM2(:, 1), caminoFM2(:, 2), 'r-', 'LineWidth', 2.4);
    end
    plot(ax2, inicioXY(1), inicioXY(2), 'wo', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.1 0.85 0.2], 'LineWidth', 1.2);
    plot(ax2, objetivoXY(end,1), objetivoXY(end,2), 'wp', 'MarkerSize', 12, ...
        'MarkerFaceColor', [0.95 0.15 0.15], 'LineWidth', 1.2);
    xlabel(ax2, 'X (m)');
    ylabel(ax2, 'Y (m)');
    title(ax2, 'Fase 2: Potencial T_2(x,y) y Frentes de Onda');
    grid(ax2, 'on');
    hold(ax2, 'off');
end

%% Panel 3: Comparativa FM2 vs A*
ax3 = subplot(1, 3, 3);
imagesc(ax3, xLim, yLim, ocupacion);
set(ax3, 'YDir', 'normal');
axis(ax3, 'equal'); axis(ax3, 'tight');
colormap(ax3, [1 1 1; 0.15 0.15 0.18]);
hold(ax3, 'on');

leyenda = {};
hLeg = [];

if ~isempty(caminoAStar)
    hA = plot(ax3, caminoAStar(:, 1), caminoAStar(:, 2), '--', ...
        'Color', [0.10 0.45 0.90], 'LineWidth', 1.6);
    hLeg(end+1) = hA;
    leyenda{end+1} = 'Ruta A*';
end

if infoFM2.encontrado && ~isempty(caminoFM2)
    hF = plot(ax3, caminoFM2(:, 1), caminoFM2(:, 2), '-', ...
        'Color', [0.90 0.15 0.15], 'LineWidth', 2.2);
    hLeg(end+1) = hF;
    leyenda{end+1} = 'Ruta FM^2';
end

if esMultitramo && isfield(infoFM2, 'waypoints')
    wps = infoFM2.waypoints;
    hI = plot(ax3, wps(1,1), wps(1,2), 'ko', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.1 0.85 0.2]);
    hW = plot(ax3, wps(2:end-1,1), wps(2:end-1,2), 'ko', 'MarkerSize', 6, ...
        'MarkerFaceColor', [1.0 0.8 0.1]);
    hLeg = [hLeg, hI, hW];
    leyenda = [leyenda, {'Inicio/Fin (S1)', 'Salas (S2-S9)'}];
else
    hI = plot(ax3, inicioXY(1), inicioXY(2), 'ko', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.1 0.85 0.2]);
    hO = plot(ax3, objetivoXY(end,1), objetivoXY(end,2), 'kp', 'MarkerSize', 12, ...
        'MarkerFaceColor', [0.95 0.2 0.2]);
    hLeg = [hLeg, hI, hO];
    leyenda = [leyenda, {'Inicio', 'Objetivo'}];
end

legend(ax3, hLeg, leyenda, 'Location', 'northwest');
xlabel(ax3, 'X (m)');
ylabel(ax3, 'Y (m)');
if ~isempty(caminoAStar)
    title(ax3, 'Comparativa FM^2 vs A* (9 Salas)');
else
    title(ax3, 'Trayectoria FM^2 en el Museo');
end
grid(ax3, 'on');
hold(ax3, 'off');

end
