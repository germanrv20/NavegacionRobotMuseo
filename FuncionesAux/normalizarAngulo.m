function angulo = normalizarAngulo(angulo)
% Normaliza un angulo al intervalo [-pi, pi].
angulo = atan2(sin(angulo),cos(angulo));
end
