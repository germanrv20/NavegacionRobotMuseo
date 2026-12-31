% Verificacion rapida de conexion con Apolo (odometria y LiDAR LMS100)
apoloUpdate();

balizas = apoloGetLaserLandMarks('LMS100')
scanLaser = apoloGetLaserData('LMS100');
fprintf('Haces LiDAR LMS100: %d | Dist. min: %.2f m | Dist. max: %.2f m\n', ...
    numel(scanLaser), min(scanLaser), max(scanLaser));

for i = 1:20
    apoloMoveMRobot('Marvin', [0.3, 0.0], 0.1);
    apoloUpdate();
end

odo = apoloGetOdometry('Marvin')
real = apoloGetLocationMRobot('Marvin')
