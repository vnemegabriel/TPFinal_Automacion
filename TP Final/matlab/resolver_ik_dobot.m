function [q_sol, pos_err] = resolver_ik_dobot(robot, T_des, q_seed, cfg)
% RESOLVER_IK_DOBOT Resuelve IK continua y robusta para el Dobot Magician E6.
%
%   [q_sol, pos_err] = resolver_ik_dobot(robot, T_des, q_seed, cfg)
%
%   Intenta primero convergencia rapida por Levenberg-Marquardt (robot.ikine)
%   desde q_seed para preservar continuidad de rama (codo arriba). Si el
%   error supera 0.1 mm o viola limites articulares, reintenta con una
%   semilla geometrica analitica en J1 y robot.ikcon.
%
%   ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

    if isa(T_des, 'SE3')
        T_mat = double(T_des);
        T_se3 = T_des;
    else
        T_mat = T_des;
        T_se3 = SE3(T_des);
    end
    p_des = T_mat(1:3, 4);

    if nargin < 3 || isempty(q_seed)
        q_seed = cfg.q_home_rad;
    end

    % Intento 1: ikine desde q_seed (preserva rama y es muy preciso)
    q_sol = [];
    pos_err = inf;
    try
        q_try = robot.ikine(T_se3, 'q0', q_seed, 'tol', 1e-6, 'ilimit', 300);
        if ~isempty(q_try) && all(isfinite(q_try))
            q_try = wrap_to_limits(q_try, q_seed, cfg.qlim_rad);
            T_chk = double(robot.fkine(q_try));
            err_try = norm(T_chk(1:3, 4) - p_des);
            in_lim = all(q_try >= cfg.qlim_rad(:, 1)' - 1e-3) && ...
                     all(q_try <= cfg.qlim_rad(:, 2)' + 1e-3);
            if in_lim && err_try < 0.1
                q_sol = q_try;
                pos_err = err_try;
                return;
            end
        end
    catch
        % Continuar al respaldo
    end

    % Intento 2: semilla geometrica codo-arriba (J1 analitico con offset d4)
    r_xy = hypot(p_des(1), p_des(2));
    j1_geom = atan2(p_des(2), p_des(1)) + asin(min(0.95, cfg.dh.d4 / max(r_xy, 1.0)));
    q_geom = [j1_geom, deg2rad(-20), deg2rad(-85), deg2rad(15), deg2rad(90), 0];

    candidates = {q_geom, q_seed, cfg.q_home_rad};
    best_q = q_seed;
    best_err = inf;

    for c = 1:numel(candidates)
        seed_c = candidates{c};
        % Probar ikine con semilla c
        try
            q_try = robot.ikine(T_se3, 'q0', seed_c, 'tol', 1e-6, 'ilimit', 400);
            if ~isempty(q_try) && all(isfinite(q_try))
                q_try = wrap_to_limits(q_try, q_seed, cfg.qlim_rad);
                T_chk = double(robot.fkine(q_try));
                err_try = norm(T_chk(1:3, 4) - p_des);
                in_lim = all(q_try >= cfg.qlim_rad(:, 1)' - 1e-3) && ...
                         all(q_try <= cfg.qlim_rad(:, 2)' + 1e-3);
                if in_lim && err_try < best_err
                    best_q = q_try;
                    best_err = err_try;
                    if best_err < 0.05
                        q_sol = best_q;
                        pos_err = best_err;
                        return;
                    end
                end
            end
        catch
        end

        % Probar ikcon con semilla c
        try
            q_try = robot.ikcon(T_se3, seed_c);
            T_chk = double(robot.fkine(q_try));
            err_try = norm(T_chk(1:3, 4) - p_des);
            if err_try < best_err
                best_q = q_try;
                best_err = err_try;
            end
        catch
        end
    end

    q_sol = best_q;
    pos_err = best_err;
end

function q_out = wrap_to_limits(q_in, q_ref, qlim)
    % Ajusta multiplos de 2*pi para mantener cercania a q_ref dentro de qlim
    q_out = q_in;
    for j = 1:numel(q_in)
        k_best = round((q_ref(j) - q_in(j)) / (2*pi));
        cand = q_in(j) + 2*pi * k_best;
        if cand >= qlim(j, 1) && cand <= qlim(j, 2)
            q_out(j) = cand;
        else
            % Envolver a [-pi, pi] si cabe en los limites
            cand2 = atan2(sin(q_in(j)), cos(q_in(j)));
            if cand2 >= qlim(j, 1) && cand2 <= qlim(j, 2)
                q_out(j) = cand2;
            end
        end
    end
end
