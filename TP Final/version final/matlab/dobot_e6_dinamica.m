function robot = dobot_e6_dinamica(escala_masa, carga_kg)
% DOBOT_E6_DINAMICA Modelo dinamico del Dobot E6 en unidades SI (m, kg, kg*m^2).
%   robot = dobot_e6_dinamica()            modelo nominal
%   robot = dobot_e6_dinamica(1.2, 0.010)  "robot real": masas +20 % y pieza de 10 g en la ventosa
%
% Cinematica: la misma DH de dobot_e6.m (pasada a metros).
% Dinamica: masa, centro de masa e inercia de cada eslabon tomados del URDF oficial
% (me6_robot.urdf) y expresados en el sistema DH de cada eslabon. Como cada sistema URDF
% y el sistema DH del mismo eslabon estan pegados al mismo cuerpo, la transformacion
% entre ambos es constante: r_DH = X*r_URDF, I_DH = R_X*I_URDF*R_X'.
% Verificacion: la gravedad G(q) de este modelo coincide con dV/dq calculado con el URDF.
% Nota: el URDF no incluye motores ni reductores, asi que las inercias son chicas.

    if nargin < 1, escala_masa = 1.0; end
    if nargin < 2, carga_kg = 0.0; end

    d1 = 0.1668; a2 = 0.18906; a3 = 0.160; d4 = 0.086; d5 = 0.101; d6 = 0.047; Ltool = 0.065;

    % m [kg], r [m] (centro de masa en el sistema DH), I [kg mm^2] (respecto del centro de masa)
    m = [0.09055 0.26214 0.16578 0.05133 0.06987 0.02004];
    r = [-0.00017 -0.01269  0.00830;
         -0.10113  0.00000  0.08483;
         -0.08834 -0.00029  0.00188;
         -0.00000 -0.00832  0.00868;
          0.00000  0.00779 -0.01055;
          0.00001 -0.00203  0.01111];
    I = cat(3, ...
        [106.77 0.294 0.383; 0.294 110.95 -26.111; 0.383 -26.111 126.00], ...
        [184.65 0.091 5.920; 0.091 1517.05 0.023; 5.920 0.023 1602.56], ...
        [136.36 -2.818 33.487; -2.818 830.43 0.947; 33.487 0.947 875.01], ...
        [40.10 0.004 0.001; 0.004 47.97 -10.011; 0.001 -10.011 45.29], ...
        [54.48 -0.003 0.008; -0.003 62.70 8.257; 0.008 8.257 56.01], ...
        [7.30 0.003 -0.000; 0.003 6.84 0.031; -0.000 0.031 12.91]) * 1e-6;

    m = m * escala_masa;
    I = I * escala_masa;
    if carga_kg > 0
        % Pieza en la punta de la ventosa: masa puntual que se suma al eslabon 6
        rc = [0 0 Ltool];
        r(6,:) = (m(6)*r(6,:) + carga_kg*rc) / (m(6) + carga_kg);
        m(6) = m(6) + carga_kg;
    end

    dh = [d1 0 pi/2 -pi/2; 0 a2 0 pi/2; 0 a3 0 0; d4 0 pi/2 pi/2; d5 0 -pi/2 0; d6 0 0 0]; % d a alpha offset
    for i = 1:6
        L(i) = Link('d', dh(i,1), 'a', dh(i,2), 'alpha', dh(i,3), 'offset', dh(i,4), ...
                    'm', m(i), 'r', r(i,:), 'I', I(:,:,i), 'Jm', 0, 'G', 1, 'B', 0, 'Tc', [0 0]); %#ok<AGROW>
    end
    robot = SerialLink(L, 'name', 'Dobot E6 (dinamica)');
    robot.tool = transl(0, 0, Ltool);
    robot.gravity = [0; 0; 9.81];
end
