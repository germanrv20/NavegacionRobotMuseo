function [v, omega, estado] = calcularControlRuta( ...
    posicion, theta, caminoXY, objetivoXY, cfg)
% Controlador de seguimiento de ruta con punto adelantado (look-ahead).

distancias = hypot(caminoXY(:,1)-posicion(1), ...
                   caminoXY(:,2)-posicion(2));
[~,indiceCercano] = min(distancias);

indiceObjetivo = indiceCercano;
for j = indiceCercano:size(caminoXY,1)
    d = hypot(caminoXY(j,1)-posicion(1), ...
              caminoXY(j,2)-posicion(2));
    indiceObjetivo = j;
    if d >= cfg.distanciaLookAhead
        break;
    end
end

punto = caminoXY(indiceObjetivo,:);
dx = punto(1)-posicion(1);
dy = punto(2)-posicion(2);
distanciaPunto = hypot(dx,dy);

if distanciaPunto < 1e-6
    dx = objetivoXY(1)-posicion(1);
    dy = objetivoXY(2)-posicion(2);
end

thetaDeseada = atan2(dy,dx);
errorAngular = normalizarAngulo(thetaDeseada-theta);

if abs(errorAngular) > cfg.umbralGiro
    v = 0;
    omega = sign(errorAngular)*min(cfg.velocidadAngularMax, ...
        max(0.15,cfg.KpAngular*abs(errorAngular)));
    estado = 'Girando';
else
    v = cfg.velocidadLineal*max(0.35,cos(errorAngular));
    omega = max(-cfg.velocidadAngularMax, ...
        min(cfg.velocidadAngularMax,cfg.KpAngular*errorAngular));
    if distanciaPunto < 0.25
        v = min(v,0.08);
    end
    estado = 'Avanzando';
end
end
