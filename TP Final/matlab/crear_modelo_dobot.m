function [robot, cfg] = crear_modelo_dobot(cfg)
% CREAR_MODELO_DOBOT Construye el modelo SerialLink (RTB) del Dobot Magician E6.
%
%   [robot, cfg] = crear_modelo_dobot() usa los parametros de config_dobot_e6().
%   [robot, cfg] = crear_modelo_dobot(cfg) usa la estructura cfg provista.
%
%   El modelo incluye las 6 articulaciones rotacionales (DH Estandar), los
%   limites articulares oficiales del datasheet (.qlim) y la transformacion
%   de herramienta (.tool) correspondiente a la ventosa electrica DOBOT ES01.
%
%   Tambien expone la funcion auxiliar verificar_limites_seguros(q, T, cfg)
%   en su propio archivo o como funcion local/independiente. Ver archivo
%   verificar_limites_seguros.m para uso directo desde otros scripts.
%
%   ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

    if nargin < 1 || isempty(cfg)
        cfg = config_dobot_e6();
    end

    % Crear los 6 eslabones con convencion DH Estandar
    L = repmat(Link(), 1, cfg.dof);
    for i = 1:cfg.dof
        d_i      = cfg.dh.table(i, 1);
        a_i      = cfg.dh.table(i, 2);
        alpha_i  = cfg.dh.table(i, 3);
        offset_i = cfg.dh.table(i, 4);

        L(i) = Link('d', d_i, 'a', a_i, 'alpha', alpha_i, ...
                    'offset', offset_i, 'standard');
        L(i).qlim = cfg.qlim_rad(i, :);
    end

    % Ensamblar el manipulador SerialLink
    robot = SerialLink(L, 'name', cfg.robot_name);
    robot.tool = cfg.tool.T_tool;
    robot.qlim = cfg.qlim_rad;
end
