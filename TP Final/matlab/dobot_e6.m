function [robot, cfg, urdf_robot] = dobot_e6()
% DOBOT_E6 Modelo DH exacto del Dobot Magician E6 derivado del URDF oficial
% (Dobot-Arm/DOBOT_6Axis_ROS2_V4 -> dobot_rviz/urdf/me6_robot.urdf) + ventosa ES01.
% Unidades: mm y rad.

    % Parametros DH estandar exactos extraidos de me6_robot.urdf (mm)
    cfg.dh = struct('d1', 166.8, 'a2', 189.06, 'a3', 160.0, ...
                    'd4', 86.0,  'd5', 101.0,  'd6', 47.0, 'Ltool', 65.0);

    % Limites articulares oficiales del URDF (rad) y margenes seguros
    cfg.qlim_rad = [
        -6.2700,  6.2700;
        -2.3560,  2.3560;
        -2.6878,  2.6878;
        -2.7925,  2.7925;
        -3.0194,  3.0194;
        -6.2700,  6.2700
    ];
    cfg.qlim_safe = cfg.qlim_rad * 0.95;
    cfg.vmax_deg_s = 120;

    % Posicion de reposo (codo arriba sobre la mesa +X, ventosa apuntando abajo)
    cfg.q_home_deg = [90, -25, -85, 20, 90, 0];
    cfg.q_home     = deg2rad(cfg.q_home_deg);

    % Limites cartesianos seguros (mm) y geometria de la tarea
    cfg.r_min_mm = 80;
    cfg.r_max_mm = 450;
    cfg.z_table  = 0;
    cfg.z_min    = 10;
    cfg.z_safe   = 130;
    cfg.mat_x    = [150, 350];   % Mesa de corte 200x260 mm frente al robot
    cfg.mat_y    = [-130, 130];

    % Cubos 2x2x2 cm y cuadrado objetivo 4x4 cm en una esquina de la mesa
    cfg.block_mm      = 20;
    cfg.target_sq_mm  = 40;
    cfg.target_center = [cfg.mat_x(2) - 25, cfg.mat_y(1) + 25]; % [325, -105] mm

    % Modelo Peter Corke Robotics Toolbox (SerialLink)
    p = cfg.dh;
    L = [
        Link('d', p.d1, 'a', 0,    'alpha',  pi/2, 'offset', -pi/2, 'qlim', cfg.qlim_rad(1,:))
        Link('d', 0,    'a', p.a2, 'alpha',  0,    'offset',  pi/2, 'qlim', cfg.qlim_rad(2,:))
        Link('d', 0,    'a', p.a3, 'alpha',  0,    'offset',  0,    'qlim', cfg.qlim_rad(3,:))
        Link('d', p.d4, 'a', 0,    'alpha',  pi/2, 'offset',  pi/2, 'qlim', cfg.qlim_rad(4,:))
        Link('d', p.d5, 'a', 0,    'alpha', -pi/2, 'offset',  0,    'qlim', cfg.qlim_rad(5,:))
        Link('d', p.d6, 'a', 0,    'alpha',  0,    'offset',  0,    'qlim', cfg.qlim_rad(6,:))
    ];
    robot = SerialLink(L, 'name', 'Dobot Magician E6');
    robot.tool = transl(0, 0, p.Ltool);

    % Modelo URDF oficial (opcional, para verificacion cruzada / visualizacion 3D)
    cfg.urdf_path = fullfile(fileparts(mfilename('fullpath')), '..', 'urdf', 'me6_robot.urdf');
    if nargout >= 3 && exist(cfg.urdf_path, 'file')
        urdf_robot = importrobot(cfg.urdf_path, 'DataFormat', 'row');
    else
        urdf_robot = [];
    end
end
