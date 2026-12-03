function [ok, motivos, info] = verificar_limites_seguros(q, T, cfg, obstacles)
% VERIFICAR_LIMITES_SEGUROS Valida limites articulares, zona de trabajo y colisiones.
%
%   [ok, motivos, info] = verificar_limites_seguros(q, T, cfg)
%   [ok, motivos, info] = verificar_limites_seguros(q, T, cfg, obstacles)
%
%   Entradas:
%     q         - Vector 1x6 de angulos articulares [rad]
%     T         - Pose TCP (objeto SE3 o matriz homogenea 4x4) en [mm]
%     cfg       - Estructura de configuracion devuelta por config_dobot_e6()
%     obstacles - (Opcional) Arreglo de structs con campos .x_lim, .y_lim,
%                 .z_lim ([min max] en mm) y .name
%
%   Salidas:
%     ok        - true si cumple todas las restricciones de seguridad
%     motivos   - Cell array con descripcion de violaciones (vacio si ok=true)
%     info      - Struct con metricas calculadas (p_mm, r_xy_mm, r_3d_mm, etc.)
%
%   ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

    if nargin < 4
        obstacles = [];
    end

    motivos = {};
    q = reshape(q, 1, []);

    % Extraer posicion cartesiana del TCP en mm
    if isa(T, 'SE3')
        p = T.t(:);
    else
        p = T(1:3, 4);
    end

    r_xy = hypot(p(1), p(2));
    r_3d = norm(p - [0; 0; cfg.dh.d1]);

    % 1. Limites articulares oficiales (datasheet)
    tol_q = deg2rad(0.05);
    q_hard_ok = all(q >= (cfg.qlim_rad(:, 1)' - tol_q)) && ...
                all(q <= (cfg.qlim_rad(:, 2)' + tol_q));
    if ~q_hard_ok
        idx = find(q < (cfg.qlim_rad(:, 1)' - tol_q) | q > (cfg.qlim_rad(:, 2)' + tol_q));
        motivos{end+1} = sprintf('Limite articular oficial excedido en J%s', mat2str(idx)); %#ok<AGROW>
    end

    % 2. Limites articulares operativos seguros
    q_safe_ok = all(q >= (cfg.q_safe_lim_rad(:, 1)' - tol_q)) && ...
                all(q <= (cfg.q_safe_lim_rad(:, 2)' + tol_q));

    % 3. Colision con mesa / plancha de corte
    if p(3) < cfg.z_min_tcp_mm
        motivos{end+1} = sprintf('Colision con mesa: z = %.2f mm < %.2f mm', ...
                                 p(3), cfg.z_min_tcp_mm); %#ok<AGROW>
    end

    % 4. Zona ciega interior alrededor de la base
    if r_xy < cfg.blind_rad_mm
        motivos{end+1} = sprintf('Ingreso en zona ciega interior: r_xy = %.2f mm < %.2f mm', ...
                                 r_xy, cfg.blind_rad_mm); %#ok<AGROW>
    end

    % 5. Alcance maximo del manipulador (considerando longitud de ventosa)
    max_reach_eff = cfg.reach_max_mm + cfg.tool.L_tool_mm;
    if r_3d > max_reach_eff
        motivos{end+1} = sprintf('Alcance maximo excedido: r_3d = %.2f mm > %.2f mm', ...
                                 r_3d, max_reach_eff); %#ok<AGROW>
    end

    % 6. Colision con obstaculos opcionales (cajas AABB en mm)
    if ~isempty(obstacles)
        for k = 1:numel(obstacles)
            obs = obstacles(k);
            in_x = p(1) >= obs.x_lim(1) && p(1) <= obs.x_lim(2);
            in_y = p(2) >= obs.y_lim(1) && p(2) <= obs.y_lim(2);
            in_z = p(3) >= obs.z_lim(1) && p(3) <= obs.z_lim(2);
            if in_x && in_y && in_z
                obs_name = 'obstaculo';
                if isfield(obs, 'name') && ~isempty(obs.name)
                    obs_name = obs.name;
                end
                motivos{end+1} = sprintf('Colision con %s en [%.1f, %.1f, %.1f] mm', ...
                                         obs_name, p(1), p(2), p(3)); %#ok<AGROW>
            end
        end
    end

    ok = isempty(motivos);

    info.p_mm          = p(:)';
    info.r_xy_mm       = r_xy;
    info.r_3d_mm       = r_3d;
    info.q_hard_ok     = q_hard_ok;
    info.q_safe_ok     = q_safe_ok;
end
