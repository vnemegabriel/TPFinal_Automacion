function cfg = config_dobot_e6()
% CONFIG_DOBOT_E6 Parametros geometricos, cinematicos y de tarea del Dobot Magician E6.
%
%   cfg = config_dobot_e6() devuelve una estructura con todos los parametros
%   del robot Dobot Magician E6 (6 GDL, arquitectura tipo UR) equipado con
%   ventosa electrica DOBOT ES01, asi como la geometria de la celda de trabajo
%   (plancha de corte, cubos de 20x20x20 mm y zona de apilado de 40x40 mm).
%
%   NOTA IMPORTANTE SOBRE PARAMETROS DH:
%   Los parametros DH exactos del firmware V4 del Dobot Magician E6 no se
%   publican en los manuales oficiales. Los valores aqui definidos son
%   NOMINALES (consistentes con el alcance maximo oficial de 450 mm, altura
%   de base ~103 mm y arquitectura tipo UR) y estan claramente comentados
%   como "NOMINAL - actualizar con PositiveKin en laboratorio" para ser
%   calibrados contra el robot fisico mediante PositiveKin(J1..J6).
%
%   ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

    %% 1. Identificacion del robot
    cfg.robot_name = 'Dobot Magician E6';
    cfg.dof        = 6;
    cfg.units      = 'mm';

    %% 2. Parametros DH Estandar (convencion Craig/Spong clasica en RTB: [theta, d, a, alpha, offset])
    % Todos los valores en milimetros (mm) y radianes (rad).
    % NOMINAL - actualizar con PositiveKin en laboratorio
    cfg.dh.d1 = 167.0;   % [mm] Altura base al eje hombro J2 (NOMINAL - actualizar con PositiveKin en laboratorio)
    cfg.dh.a2 = 189.0;   % [mm] Longitud brazo superior J2->J3 (NOMINAL - actualizar con PositiveKin en laboratorio)
    cfg.dh.a3 = 167.0;   % [mm] Longitud antebrazo J3->J4      (NOMINAL - actualizar con PositiveKin en laboratorio)
    cfg.dh.d4 = 101.0;   % [mm] Offset lateral de muneca J4     (NOMINAL - actualizar con PositiveKin en laboratorio)
    cfg.dh.d5 =  86.0;   % [mm] Offset de muneca J5             (NOMINAL - actualizar con PositiveKin en laboratorio)
    cfg.dh.d6 =  65.0;   % [mm] Distancia a brida final J6      (NOMINAL - actualizar con PositiveKin en laboratorio)

    % Offsets angulares para que q = [0 0 0 0 0 0] corresponda a la pose vertical
    % erguida del E6 y que Z_tool apunte hacia abajo (-Z0) en la zona de trabajo.
    cfg.dh.alpha  = [pi/2, 0, 0, pi/2, -pi/2, 0];
    cfg.dh.offset = [0, pi/2, 0, pi/2, 0, 0];

    % Matriz resumen DH: [d, a, alpha, offset] por fila (articulaciones 1..6)
    cfg.dh.table = [ ...
        cfg.dh.d1, 0,         cfg.dh.alpha(1), cfg.dh.offset(1);
        0,         cfg.dh.a2, cfg.dh.alpha(2), cfg.dh.offset(2);
        0,         cfg.dh.a3, cfg.dh.alpha(3), cfg.dh.offset(3);
        cfg.dh.d4, 0,         cfg.dh.alpha(4), cfg.dh.offset(4);
        cfg.dh.d5, 0,         cfg.dh.alpha(5), cfg.dh.offset(5);
        cfg.dh.d6, 0,         cfg.dh.alpha(6), cfg.dh.offset(6) ...
    ];

    %% 3. Efector final: Ventosa electrica DOBOT ES01 (DT-ES01)
    % Altura nominal del conjunto ventosa ES01 desde la brida J6 hasta la punta.
    cfg.tool.name      = 'DOBOT ES01 Electric Suction Cup';
    cfg.tool.L_tool_mm = 65.0;  % [mm] Offset axial Z desde brida (NOMINAL - medir en laboratorio)
    cfg.tool.T_tool    = transl(0, 0, cfg.tool.L_tool_mm);
    cfg.tool.mass_kg   = 0.25;  % [kg] Peso nominal ES01 (250 g)

    %% 4. Limites articulares oficiales (datasheet Dobot Magician E6) [deg y rad]
    cfg.qlim_deg = [ ...
        -360,  360;   % J1 (Base)
        -135,  135;   % J2 (Hombro)
        -154,  154;   % J3 (Codo)
        -160,  160;   % J4 (Muneca 1)
        -173,  173;   % J5 (Muneca 2)
        -360,  360    % J6 (Brida)
    ];
    cfg.qlim_rad = deg2rad(cfg.qlim_deg);

    % Limites articulares operativos seguros (margen de seguridad para evitar topes)
    cfg.q_safe_lim_deg = [ ...
        -175,  175;   % J1: evita enrollado de cables del efector
        -120,  120;   % J2: margen de 15 deg
        -140,  140;   % J3: margen de 14 deg
        -150,  150;   % J4: margen de 10 deg
        -160,  160;   % J5: margen de 13 deg
        -180,  180    % J6: rotacion controlada de herramienta
    ];
    cfg.q_safe_lim_rad = deg2rad(cfg.q_safe_lim_deg);

    % Limites de velocidad y desempeno (datasheet)
    cfg.qd_max_deg_s  = 120.0; % [deg/s] Velocidad articular maxima
    cfg.tcp_max_mm_s  = 500.0; % [mm/s]  Velocidad TCP maxima (0.5 m/s)
    cfg.repeatability = 0.1;   % [mm]    Repetibilidad (+/- 0.1 mm)
    cfg.payload_kg    = 0.75;  % [kg]    Carga util maxima

    %% 5. Envolvente fisica y limites cartesianos seguros [mm]
    cfg.reach_max_mm   = 450.0; % [mm] Radio maximo nominal de trabajo
    cfg.blind_rad_mm   =  80.0; % [mm] Radio de zona ciega interior (base)
    cfg.z_table_mm     =   0.0; % [mm] Altura de la plancha de corte en marco base

    % Caja cartesiana segura sobre la plancha de corte [min, max] en mm
    cfg.safe_box_mm = [ ...
        150.0,  370.0;   % X [mm] frente al robot
       -200.0,  110.0;   % Y [mm] ancho util de la plancha
          5.0,  300.0    % Z [mm] por encima de la mesa (evita colision)
    ];

    %% 6. Configuracion de reposo (Home)
    % Pose segura elevada sobre la plancha de corte (codo arriba, Z_tcp = [0,0,-1])
    % Cumple q2 + q3 + q4 = -90 deg y q5 = +90 deg -> ventosa vertical hacia abajo.
    cfg.q_home_deg = [0, -15, -80, 5, 90, 0];
    cfg.q_home_rad = deg2rad(cfg.q_home_deg);

    % Orientacion estandar del TCP para pick & place vertical (Z_tcp = [0, 0, -1])
    % Matriz de rotacion 3x3: X_tcp = +X0, Y_tcp = -Y0, Z_tcp = -Z0 (Rx(180 deg))
    cfg.R_pick = trotx(pi);
    cfg.R_pick = cfg.R_pick(1:3, 1:3);

    %% 7. Geometria de la tarea: plancha de corte, cubos y zona de apilado
    % Plancha de corte ubicada frente al robot en z = z_table_mm (200 x 260 mm)
    cfg.mat.x_range_mm = [160.0, 360.0];  % 200 mm de profundidad
    cfg.mat.y_range_mm = [-180.0,  80.0]; % 260 mm de ancho
    cfg.mat.z_mm       = cfg.z_table_mm;

    % Cubos a manipular: 3 cubos de 20 x 20 x 20 mm (2 x 2 x 2 cm)
    cfg.block_size_mm  = [20.0, 20.0, 20.0]; % [Lx, Ly, Lz] mm
    cfg.num_blocks     = 3;

    % Zona objetivo de apilado: cuadrado de 40 x 40 mm (4 x 4 cm) en una esquina
    % de la plancha de corte (esquina delantera izquierda: X max, Y min)
    cfg.target_zone.size_mm   = [40.0, 40.0];
    cfg.target_zone.corner_mm = [cfg.mat.x_range_mm(2) - 40.0, cfg.mat.y_range_mm(1)]; % [320, -180]
    cfg.target_zone.center_mm = cfg.target_zone.corner_mm + cfg.target_zone.size_mm / 2; % [340, -160]

    % Alturas de transito y aproximacion [mm]
    cfg.z_safe_mm     = 130.0; % [mm] Plano seguro de transito libre de obstaculos
    cfg.z_approach_mm =  45.0; % [mm] Despeje vertical sobre el punto de agarre/apilado
    cfg.z_min_tcp_mm  =  10.0; % [mm] Altura minima permitida para el TCP (protege mesa)

    %% 8. Parametros de validacion cinematica y carpeta de salida
    cfg.manip_min = 1e-3; % Umbral minimo de manipulabilidad (Yoshikawa)

    script_dir = fileparts(mfilename('fullpath'));
    cfg.fig_dir = fullfile(script_dir, 'figuras');
    if ~exist(cfg.fig_dir, 'dir')
        mkdir(cfg.fig_dir);
    end
end
