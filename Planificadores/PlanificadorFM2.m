function [caminoXY, info] = PlanificadorFM2( ...
    ocupacion, inicioXY, objetivoXY, mapa, resolucion, cfgFM2)
% Planificador Fast Marching Square (FM2). Soporta destino unico (1x2) o ruta multitramo (Mx2).

tInicio = tic;

%% Parametros y validacion

if nargin < 6 || isempty(cfgFM2)
    cfgFM2 = struct();
end

if ~isfield(cfgFM2, 'distanciaSaturacion'), cfgFM2.distanciaSaturacion = 1.50; end
if ~isfield(cfgFM2, 'exponenteVelocidad'),  cfgFM2.exponenteVelocidad  = 1.50; end
if ~isfield(cfgFM2, 'pasoGradiente'),       cfgFM2.pasoGradiente       = 0.35; end
if ~isfield(cfgFM2, 'paradaTemprana'),      cfgFM2.paradaTemprana      = true; end
if ~isfield(cfgFM2, 'margenParada'),        cfgFM2.margenParada        = 1.08; end
if ~isfield(cfgFM2, 'velocidadMinima'),     cfgFM2.velocidadMinima     = 1e-3; end
if ~isfield(cfgFM2, 'verbose'),             cfgFM2.verbose             = true; end

[numFilas, numColumnas] = size(ocupacion);
ocupacion = logical(ocupacion);

if ~isnumeric(inicioXY) || numel(inicioXY) ~= 2 || any(~isfinite(inicioXY(:)))
    error('El inicio debe tener formato [x y].');
end
inicioXY = reshape(inicioXY, 1, 2);

if ~isnumeric(objetivoXY) || isempty(objetivoXY) || any(~isfinite(objetivoXY(:)))
    error('El objetivo debe ser [x y] (1x2) o una matriz de waypoints Mx2.');
end

if numel(objetivoXY) == 2
    objetivos = reshape(objetivoXY, 1, 2);
elseif size(objetivoXY, 2) == 2
    objetivos = objetivoXY;
else
    error('El objetivo debe tener formato [x y] o Mx2.');
end

if size(objetivos, 1) > 1 && hypot(objetivos(1,1) - inicioXY(1), objetivos(1,2) - inicioXY(2)) < 1e-3
    objetivos = objetivos(2:end, :);
end

waypoints = [inicioXY; objetivos];
numTramos = size(waypoints, 1) - 1;
esMultitramo = numTramos > 1;

%% Validar waypoints

[colsWP, filsWP] = MetrosAPixeles(waypoints, mapa, resolucion);

for w = 1:size(waypoints, 1)
    if filsWP(w) < 1 || filsWP(w) > numFilas || ...
       colsWP(w) < 1 || colsWP(w) > numColumnas
        error('El waypoint %d [%.2f, %.2f] esta fuera del mapa.', ...
            w, waypoints(w,1), waypoints(w,2));
    end
    if ocupacion(filsWP(w), colsWP(w))
        error('El waypoint %d [%.2f, %.2f] esta en una celda ocupada.', ...
            w, waypoints(w,1), waypoints(w,2));
    end
end

%% Fase 1: Mapa de velocidades W(x,y) desde obstaculos

dSatCeldas = max(1, cfgFM2.distanciaSaturacion / resolucion);

semillasObs = find(ocupacion);
if isempty(semillasObs)
    T1Celdas = dSatCeldas * ones(numFilas, numColumnas);
else
    velUniforme = ones(numFilas, numColumnas);
    [T1Celdas, ~] = fastMarching2D( ...
        velUniforme, semillasObs, false(numFilas, numColumnas), ...
        0, dSatCeldas);
    T1Celdas(~isfinite(T1Celdas)) = dSatCeldas;
end

distanciaObstaculos = T1Celdas * resolucion;

mapaVelocidad = min(distanciaObstaculos / cfgFM2.distanciaSaturacion, 1.0) ...
                .^ cfgFM2.exponenteVelocidad;
mapaVelocidad(~ocupacion) = max(mapaVelocidad(~ocupacion), cfgFM2.velocidadMinima);
mapaVelocidad(ocupacion)  = 0;

%% Fases 2 y 3: Potencial T2 y extraccion de trayectoria por tramos

caminoXY = zeros(0, 2);
distanciaTotal = 0;
costeTotal = 0;
iteracionesTotales = 0;
todosEncontrados = true;
mapaPotencialUltimo = inf(numFilas, numColumnas);

tramos = repmat(struct( ...
    'inicio', [0 0], ...
    'objetivo', [0 0], ...
    'encontrado', false, ...
    'distancia', inf, ...
    'coste', inf, ...
    'iteraciones', 0, ...
    'idxInicio', 0, ...
    'idxFin', 0), numTramos, 1);

for t = 1:numTramos
    pIni = waypoints(t, :);
    pObj = waypoints(t + 1, :);

    fIni = filsWP(t);     cIni = colsWP(t);
    fObj = filsWP(t + 1); cObj = colsWP(t + 1);

    tramos(t).inicio   = pIni;
    tramos(t).objetivo = pObj;

    if fIni == fObj && cIni == cObj
        tramoXY = [pIni; pObj];
        dTramo = hypot(pObj(1) - pIni(1), pObj(2) - pIni(2));
        tramos(t).encontrado  = true;
        tramos(t).distancia   = dTramo;
        tramos(t).coste       = 0;
        tramos(t).iteraciones = 0;
    else
        idxObj = sub2ind([numFilas, numColumnas], fObj, cObj);
        idxIni = sub2ind([numFilas, numColumnas], fIni, cIni);

        if cfgFM2.paradaTemprana
            objetivoParada = idxIni;
        else
            objetivoParada = 0;
        end

        [T2, iters] = fastMarching2D( ...
            mapaVelocidad, idxObj, ocupacion, ...
            objetivoParada, inf, cfgFM2.margenParada);

        mapaPotencialUltimo = T2;
        iteracionesTotales = iteracionesTotales + iters;

        okTramo = isfinite(T2(fIni, cIni));
        tramoXY = [];

        if okTramo
            cIniCont = (pIni(1) - mapa.xMin) / resolucion + 1;
            fIniCont = (pIni(2) - mapa.yMin) / resolucion + 1;
            cObjCont = (pObj(1) - mapa.xMin) / resolucion + 1;
            fObjCont = (pObj(2) - mapa.yMin) / resolucion + 1;

            tramoRC = extraerTrayectoriaGradiente( ...
                T2, ocupacion, ...
                [fIniCont, cIniCont], ...
                [fObjCont, cObjCont], ...
                cfgFM2.pasoGradiente);

            if ~isempty(tramoRC)
                [xT, yT] = PixelesAMetros(tramoRC, mapa, resolucion);
                tramoXY = [xT, yT];
                tramoXY(1, :)   = pIni;
                tramoXY(end, :) = pObj;
            else
                okTramo = false;
            end
        end

        if ~okTramo
            todosEncontrados = false;
            tramos(t).encontrado  = false;
            tramos(t).iteraciones = iters;
            break;
        end

        difsT = diff(tramoXY, 1, 1);
        dTramo = sum(hypot(difsT(:, 1), difsT(:, 2)));
        cTramo = T2(fIni, cIni);

        tramos(t).encontrado  = true;
        tramos(t).distancia   = dTramo;
        tramos(t).coste       = cTramo;
        tramos(t).iteraciones = iters;
        costeTotal = costeTotal + cTramo;
    end

    if isempty(caminoXY)
        tramos(t).idxInicio = 1;
        caminoXY = tramoXY;
    else
        tramos(t).idxInicio = size(caminoXY, 1);
        caminoXY = [caminoXY; tramoXY(2:end, :)]; %#ok<AGROW>
    end
    tramos(t).idxFin = size(caminoXY, 1);
    distanciaTotal = distanciaTotal + tramos(t).distancia;
end

if ~todosEncontrados
    caminoXY = [];
    distanciaTotal = inf;
    costeTotal = inf;
end

tiempoCalculo = toc(tInicio);

%% Resumen y salida

if cfgFM2.verbose
    if todosEncontrados
        if esMultitramo
            fprintf('\nRECORRIDO MULTITRAMO ENCONTRADO CON FAST MARCHING SQUARE (FM2)\n');
            fprintf('Tramos completados: %d/%d\n', numTramos, numTramos);
        else
            fprintf('\nCAMINO ENCONTRADO CON FAST MARCHING SQUARE (FM2)\n');
        end
        fprintf('Puntos de la trayectoria: %d\n', size(caminoXY, 1));
        fprintf('Distancia total: %.2f m\n', distanciaTotal);
        fprintf('Tiempo de calculo: %.3f s (%d nodos expandidos)\n', ...
            tiempoCalculo, iteracionesTotales);
    else
        fprintf('\nFM2: NO SE HA ENCONTRADO CAMINO COMPLETO.\n');
    end
end

info.encontrado          = todosEncontrados;
info.iteraciones         = iteracionesTotales;
info.algoritmo           = 'FM2';
info.esMultitramo        = esMultitramo;
info.waypoints           = waypoints;
info.tramos              = tramos;
info.tiempoCalculo       = tiempoCalculo;
info.mapaVelocidad       = mapaVelocidad;
info.mapaPotencial       = mapaPotencialUltimo;
info.distanciaObstaculos = distanciaObstaculos;
info.cfg                 = cfgFM2;
info.coste               = costeTotal;
info.distancia           = distanciaTotal;

end

%% Fast Marching 2D (Eikonal con min-heap binario)
function [T, iteraciones] = fastMarching2D( ...
    W, semillasIdx, obstaculos, objetivoIdx, limiteT, margenParada)

if nargin < 6 || isempty(margenParada)
    margenParada = 1.08;
end

[nF, nC] = size(W);
nTotal = nF * nC;

estado = zeros(nTotal, 1, 'uint8'); % 0=Far, 1=Trial, 2=Frozen
T      = inf(nF, nC);

heapNodos = zeros(nTotal, 1, 'int32');
heapPos   = zeros(nTotal, 1, 'int32');
heapTam   = int32(0);

semillasIdx = semillasIdx(:);
T(semillasIdx)      = 0;
estado(semillasIdx) = 2;

for s = 1:numel(semillasIdx)
    idx = semillasIdx(s);
    r = mod(idx - 1, nF) + 1;
    c = floor((idx - 1) / nF) + 1;

    for dir = 1:4
        if dir == 1
            if r == 1, continue; end
            nIdx = idx - 1;
        elseif dir == 2
            if r == nF, continue; end
            nIdx = idx + 1;
        elseif dir == 3
            if c == 1, continue; end
            nIdx = idx - nF;
        else
            if c == nC, continue; end
            nIdx = idx + nF;
        end

        if estado(nIdx) == 2 || obstaculos(nIdx)
            continue;
        end

        wVal = W(nIdx);
        if wVal <= 0
            continue;
        end

        nr = mod(nIdx - 1, nF) + 1;
        nc = floor((nIdx - 1) / nF) + 1;

        a = inf;
        if nr > 1  && estado(nIdx - 1) == 2, a = T(nIdx - 1); end
        if nr < nF && estado(nIdx + 1) == 2 && T(nIdx + 1) < a, a = T(nIdx + 1); end

        b = inf;
        if nc > 1  && estado(nIdx - nF) == 2, b = T(nIdx - nF); end
        if nc < nC && estado(nIdx + nF) == 2 && T(nIdx + nF) < b, b = T(nIdx + nF); end

        invW = 1.0 / wVal;
        if isinf(a)
            tNuevo = b + invW;
        elseif isinf(b)
            tNuevo = a + invW;
        elseif abs(a - b) >= invW
            tNuevo = min(a, b) + invW;
        else
            tNuevo = 0.5 * (a + b + sqrt(2.0 * invW * invW - (a - b) * (a - b)));
        end

        if tNuevo < T(nIdx)
            T(nIdx) = tNuevo;
            if estado(nIdx) == 0
                estado(nIdx) = 1;
                heapTam = heapTam + 1;
                pos = heapTam;
                heapNodos(pos) = nIdx;
                heapPos(nIdx)  = pos;
            else
                pos = heapPos(nIdx);
            end
            while pos > 1
                padre = bitshift(pos, -1);
                pIdx = heapNodos(padre);
                if T(nIdx) < T(pIdx)
                    heapNodos(pos)   = pIdx;
                    heapPos(pIdx)    = pos;
                    heapNodos(padre) = nIdx;
                    heapPos(nIdx)    = padre;
                    pos = padre;
                else
                    break;
                end
            end
        end
    end
end

iteraciones = 0;
objetivoAlcanzado = false;
limiteDinamico = limiteT;

while heapTam > 0
    idxActual = heapNodos(1);
    tActual   = T(idxActual);

    ultimo = heapNodos(heapTam);
    heapTam = heapTam - 1;
    heapPos(idxActual) = 0;

    if heapTam > 0
        heapNodos(1) = ultimo;
        heapPos(ultimo) = 1;
        pos = int32(1);
        tUlt = T(ultimo);
        while true
            izq = bitshift(pos, 1);
            if izq > heapTam
                break;
            end
            der = izq + 1;
            menor = izq;
            tMenor = T(heapNodos(izq));
            if der <= heapTam
                tDer = T(heapNodos(der));
                if tDer < tMenor
                    menor = der;
                    tMenor = tDer;
                end
            end
            if tMenor < tUlt
                mIdx = heapNodos(menor);
                heapNodos(pos)   = mIdx;
                heapPos(mIdx)    = pos;
                heapNodos(menor) = ultimo;
                heapPos(ultimo)  = menor;
                pos = menor;
            else
                break;
            end
        end
    end

    estado(idxActual) = 2;
    iteraciones = iteraciones + 1;

    if tActual >= limiteDinamico
        break;
    end

    if objetivoIdx > 0 && ~objetivoAlcanzado && idxActual == objetivoIdx
        objetivoAlcanzado = true;
        limiteDinamico = min(limiteT, max(tActual * margenParada, tActual + 3.0));
    end

    r = mod(idxActual - 1, nF) + 1;
    c = floor((idxActual - 1) / nF) + 1;

    for dir = 1:4
        if dir == 1
            if r == 1, continue; end
            nIdx = idxActual - 1;
        elseif dir == 2
            if r == nF, continue; end
            nIdx = idxActual + 1;
        elseif dir == 3
            if c == 1, continue; end
            nIdx = idxActual - nF;
        else
            if c == nC, continue; end
            nIdx = idxActual + nF;
        end

        if estado(nIdx) == 2 || obstaculos(nIdx)
            continue;
        end

        wVal = W(nIdx);
        if wVal <= 0
            continue;
        end

        nr = mod(nIdx - 1, nF) + 1;
        nc = floor((nIdx - 1) / nF) + 1;

        a = inf;
        if nr > 1  && estado(nIdx - 1) == 2, a = T(nIdx - 1); end
        if nr < nF && estado(nIdx + 1) == 2 && T(nIdx + 1) < a, a = T(nIdx + 1); end

        b = inf;
        if nc > 1  && estado(nIdx - nF) == 2, b = T(nIdx - nF); end
        if nc < nC && estado(nIdx + nF) == 2 && T(nIdx + nF) < b, b = T(nIdx + nF); end

        invW = 1.0 / wVal;
        if isinf(a)
            tNuevo = b + invW;
        elseif isinf(b)
            tNuevo = a + invW;
        elseif abs(a - b) >= invW
            tNuevo = min(a, b) + invW;
        else
            tNuevo = 0.5 * (a + b + sqrt(2.0 * invW * invW - (a - b) * (a - b)));
        end

        if tNuevo < T(nIdx)
            T(nIdx) = tNuevo;
            if estado(nIdx) == 0
                estado(nIdx) = 1;
                heapTam = heapTam + 1;
                pos = heapTam;
                heapNodos(pos) = nIdx;
                heapPos(nIdx)  = pos;
            else
                pos = heapPos(nIdx);
            end
            while pos > 1
                padre = bitshift(pos, -1);
                pIdx = heapNodos(padre);
                if T(nIdx) < T(pIdx)
                    heapNodos(pos)   = pIdx;
                    heapPos(pIdx)    = pos;
                    heapNodos(padre) = nIdx;
                    heapPos(nIdx)    = padre;
                    pos = padre;
                else
                    break;
                end
            end
        end
    end
end

end

%% Extraccion de trayectoria por descenso de gradiente (RK2)
function caminoRC = extraerTrayectoriaGradiente(T, ocupacion, inicioRC, objetivoRC, paso)

[nF, nC] = size(T);
[gradR, gradC] = calcularGradienteSeguro(T);

maxPasos = round((nF + nC) * 4 / max(paso, 0.1));
caminoRC = zeros(maxPasos + 2, 2);
caminoRC(1, :) = inicioRC;
nPts = 1;

r = inicioRC(1);
c = inicioRC(2);

rObj = objetivoRC(1);
cObj = objetivoRC(2);

vec8 = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];

for k = 1:maxPasos
    distObj = hypot(rObj - r, cObj - c);
    if distObj <= max(1.0, 1.5 * paso)
        nPts = nPts + 1;
        caminoRC(nPts, :) = objetivoRC;
        caminoRC = caminoRC(1:nPts, :);
        return;
    end

    [dr1, dc1, ok1] = evaluarDescenso(r, c, gradR, gradC, T);

    pasoValido = false;
    if ok1
        rMid = max(1, min(nF, r + paso * dr1));
        cMid = max(1, min(nC, c + paso * dc1));
        [dr2, dc2, ok2] = evaluarDescenso(rMid, cMid, gradR, gradC, T);

        if ok2
            dr = 0.5 * (dr1 + dr2);
            dc = 0.5 * (dc1 + dc2);
            norma = hypot(dr, dc);
            if norma > 1e-9
                dr = dr / norma;
                dc = dc / norma;
            else
                dr = dr1;
                dc = dc1;
            end
        else
            dr = dr1;
            dc = dc1;
        end

        rSig = max(1, min(nF, r + paso * dr));
        cSig = max(1, min(nC, c + paso * dc));

        rCell = round(rSig);
        cCell = round(cSig);

        if ~ocupacion(rCell, cCell) && isfinite(T(rCell, cCell))
            if nPts < 3 || hypot(rSig - caminoRC(nPts - 1, 1), cSig - caminoRC(nPts - 1, 2)) > 0.25 * paso
                r = rSig;
                c = cSig;
                pasoValido = true;
            end
        end
    end

    if ~pasoValido
        rCell = max(1, min(nF, round(r)));
        cCell = max(1, min(nC, round(c)));
        tMejor = T(rCell, cCell);
        rMejor = rCell;
        cMejor = cCell;
        for v = 1:8
            rv = rCell + vec8(v, 1);
            cv = cCell + vec8(v, 2);
            if rv >= 1 && rv <= nF && cv >= 1 && cv <= nC && ~ocupacion(rv, cv)
                if T(rv, cv) < tMejor
                    tMejor = T(rv, cv);
                    rMejor = rv;
                    cMejor = cv;
                end
            end
        end
        if rMejor == rCell && cMejor == cCell
            break;
        end
        r = double(rMejor);
        c = double(cMejor);
    end

    nPts = nPts + 1;
    caminoRC(nPts, :) = [r, c];
end

if hypot(rObj - r, cObj - c) <= 2.5
    nPts = nPts + 1;
    caminoRC(nPts, :) = objetivoRC;
    caminoRC = caminoRC(1:nPts, :);
else
    caminoRC = [];
end

end

%% Gradiente discreto protegido frente a obstaculos (T = inf)
function [gradR, gradC] = calcularGradienteSeguro(T)

[nF, nC] = size(T);
gradR = zeros(nF, nC);
gradC = zeros(nF, nC);
valido = isfinite(T);

for c = 1:nC
    for r = 1:nF
        if ~valido(r, c)
            continue;
        end
        t0 = T(r, c);

        arribaOk = (r > 1)  && valido(r - 1, c);
        abajoOk  = (r < nF) && valido(r + 1, c);
        if arribaOk && abajoOk
            gradR(r, c) = 0.5 * (T(r + 1, c) - T(r - 1, c));
        elseif arribaOk
            gradR(r, c) = max(0, t0 - T(r - 1, c));
        elseif abajoOk
            gradR(r, c) = min(0, T(r + 1, c) - t0);
        end

        izqOk = (c > 1)  && valido(r, c - 1);
        derOk = (c < nC) && valido(r, c + 1);
        if izqOk && derOk
            gradC(r, c) = 0.5 * (T(r, c + 1) - T(r, c - 1));
        elseif izqOk
            gradC(r, c) = max(0, t0 - T(r, c - 1));
        elseif derOk
            gradC(r, c) = min(0, T(r, c + 1) - t0);
        end
    end
end

end

%% Interpolacion bilineal de -grad(T)
function [dr, dc, ok] = evaluarDescenso(r, c, gradR, gradC, T)

[nF, nC] = size(T);
r1 = max(1, min(nF - 1, floor(r)));
c1 = max(1, min(nC - 1, floor(c)));
r2 = r1 + 1;
c2 = c1 + 1;

fr = max(0, min(1, r - r1));
fc = max(0, min(1, c - c1));

if isfinite(T(r1, c1)) && isfinite(T(r2, c1)) && ...
   isfinite(T(r1, c2)) && isfinite(T(r2, c2))
    gR = (1 - fr) * (1 - fc) * gradR(r1, c1) + ...
         (    fr) * (1 - fc) * gradR(r2, c1) + ...
         (1 - fr) * (    fc) * gradR(r1, c2) + ...
         (    fr) * (    fc) * gradR(r2, c2);

    gC = (1 - fr) * (1 - fc) * gradC(r1, c1) + ...
         (    fr) * (1 - fc) * gradC(r2, c1) + ...
         (1 - fr) * (    fc) * gradC(r1, c2) + ...
         (    fr) * (    fc) * gradC(r2, c2);
else
    rn = max(1, min(nF, round(r)));
    cn = max(1, min(nC, round(c)));
    gR = gradR(rn, cn);
    gC = gradC(rn, cn);
end

norma = hypot(gR, gC);
if norma > 1e-9
    dr = -gR / norma;
    dc = -gC / norma;
    ok = true;
else
    dr = 0;
    dc = 0;
    ok = false;
end

end
