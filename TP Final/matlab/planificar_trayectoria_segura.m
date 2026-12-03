function traj = planificar_trayectoria_segura(robot, P_ini, P_fin, cfg, opts)
% PLANIFICAR_TRAYECTORIA_SEGURA Planifica y valida una trayectoria libre de colisiones.
%
%   traj = planificar_trayectoria_segura(robot, P_ini, P_fin, cfg)
%   traj = planificar_trayectoria_segura(robot, P_ini, P_fin, cfg, opts)
%
%   Genera una trayectoria cartesiana segura mediante puntos de paso (via-points)
%   en un plano elevado z_safe:
%     - Modo estandar (include_home = false):
%         P_ini -> P_ini_up -> P_fin_up -> P_fin
%     - Modo ciclo completo (include_home = true):
%         q_home -> P_ini_up -> P_ini -> P_ini_up -> P_fin_up -> P_fin -> P_fin_up -> q_home
%
%   Usa ctraj() para tramos lineales cartesianos (equivalente a MovL) con
%   continuidad articular en IK (q0 = q_prev) y jtraj() para transiciones
%   desde/hacia Home (equivalente a MovJ). Valida en cada muestra:
%     - Limites articulares oficiales
%     - Colision con mesa y obstaculos
%     - Zona ciega interior y alcance maximo
%     - Indice de manipulabilidad de Yoshikawa
%
%   ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

    if nargin < 5 || isempty(opts)
        opts = struct();
    end

    % Valores por defecto de opciones
    q_start      = get_opt(opts, 'q_start', cfg.q_home_rad);
    z_safe       = get_opt(opts, 'z_safe', cfg.z_safe_mm);
    obstacles    = get_opt(opts, 'obstacles', []);
    n_vert       = get_opt(opts, 'n_vert', 20);
    n_horiz      = get_opt(opts, 'n_horiz', 35);
    n_home       = get_opt(opts, 'n_home', 35);
    dt           = get_opt(opts, 'dt', 0.05);
    include_home = get_opt(opts, 'include_home', false);
    start_at_ini = get_opt(opts, 'start_at_ini', ~include_home);

    P_ini = reshape(P_ini, 1, 3);
    P_fin = reshape(P_fin, 1, 3);
    P_ini_up = [P_ini(1), P_ini(2), z_safe];
    P_fin_up = [P_fin(1), P_fin(2), z_safe];

    make_T = @(p) SE3([cfg.R_pick, p(:); 0 0 0 1]);

    Q_all     = [];
    phase_all = {};
    q_prev    = q_start;

    % Tramo inicial desde q_home si include_home = true
    if include_home
        T_ini_up = make_T(P_ini_up);
        q_ini_up = resolver_ik_dobot(robot, T_ini_up, q_prev, cfg);
        Q_seg = jtraj(q_prev, q_ini_up, n_home);
        [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'home_a_ini_up');
        q_prev = Q_all(end, :);

        % Descenso vertical a P_ini
        T_seq = ctraj(T_ini_up, make_T(P_ini), n_vert);
        Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
        [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'descenso_pick');
        q_prev = Q_all(end, :);
    elseif ~start_at_ini
        % Ir primero desde q_prev hasta P_ini_up y bajar a P_ini
        T_prev = robot.fkine(q_prev);
        T_ini_up = make_T(P_ini_up);
        T_seq = ctraj(T_prev, T_ini_up, n_horiz);
        Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
        [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'aprox_ini_up');
        q_prev = Q_all(end, :);

        T_seq = ctraj(T_ini_up, make_T(P_ini), n_vert);
        Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
        [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'descenso_pick');
        q_prev = Q_all(end, :);
    else
        % Asegurar que q_prev corresponde a P_ini
        q_prev = resolver_ik_dobot(robot, make_T(P_ini), q_prev, cfg);
    end

    % 1. Ascenso vertical: P_ini -> P_ini_up
    T_seq = ctraj(make_T(P_ini), make_T(P_ini_up), n_vert);
    Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
    [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'ascenso_pick');
    q_prev = Q_all(end, :);

    % 2. Transito horizontal seguro: P_ini_up -> P_fin_up
    T_seq = ctraj(make_T(P_ini_up), make_T(P_fin_up), n_horiz);
    Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
    [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'transito_seguro');
    q_prev = Q_all(end, :);

    % 3. Descenso vertical: P_fin_up -> P_fin
    T_seq = ctraj(make_T(P_fin_up), make_T(P_fin), n_vert);
    Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
    [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'descenso_place');
    q_prev = Q_all(end, :);

    % Tramo final de retorno a Home si include_home = true
    if include_home
        % Ascenso vertical desde P_fin a P_fin_up
        T_seq = ctraj(make_T(P_fin), make_T(P_fin_up), n_vert);
        Q_seg = solve_ik_chain(robot, T_seq, q_prev, cfg);
        [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'ascenso_place');
        q_prev = Q_all(end, :);

        % Retorno articular a q_home
        Q_seg = jtraj(q_prev, cfg.q_home_rad, n_home);
        [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, 'fin_up_a_home');
    end

    %% Cinematica diferencial y validacion en cada punto
    N = size(Q_all, 1);
    t = (0:N-1)' * dt;

    % Velocidades y aceleraciones articulares por diferencias finitas
    Qd  = zeros(size(Q_all));
    Qdd = zeros(size(Q_all));
    for j = 1:cfg.dof
        Qd(:, j)  = gradient(Q_all(:, j), dt);
        Qdd(:, j) = gradient(Qd(:, j), dt);
    end

    P_xyz      = zeros(N, 3);
    manip      = zeros(N, 1);
    violations = {};

    for k = 1:N
        qk = Q_all(k, :);
        Tk = double(robot.fkine(qk));
        P_xyz(k, :) = Tk(1:3, 4)';

        % Indice de manipulabilidad de Yoshikawa: w = sqrt(det(J * J'))
        Jk = robot.jacob0(qk);
        manip(k) = sqrt(max(0, det(Jk * Jk')));

        [ok_k, mot_k] = verificar_limites_seguros(qk, Tk, cfg, obstacles);
        if ~ok_k
            for m = 1:numel(mot_k)
                violations{end+1} = sprintf('Paso %d (%s): %s', k, phase_all{k}, mot_k{m}); %#ok<AGROW>
            end
        end
        if manip(k) < cfg.manip_min
            violations{end+1} = sprintf('Paso %d (%s): Manipulabilidad baja (w = %.3e)', ...
                                        k, phase_all{k}, manip(k)); %#ok<AGROW>
        end
    end

    %% Empaquetar resultados
    traj.t             = t;
    traj.dt            = dt;
    traj.Q             = Q_all;
    traj.Qd            = Qd;
    traj.Qdd           = Qdd;
    traj.P_xyz         = P_xyz;
    traj.manip         = manip;
    traj.phases        = phase_all;
    traj.viapoints_xyz = [P_ini; P_ini_up; P_fin_up; P_fin];
    traj.q_end         = Q_all(end, :);
    traj.valid         = isempty(violations);
    traj.n_violations  = numel(violations);
    traj.violations    = violations;
    traj.max_qd_deg_s  = max(abs(rad2deg(Qd(:))));
    traj.min_manip     = min(manip);
end

function val = get_opt(opts, field, default_val)
    if isfield(opts, field) && ~isempty(opts.(field))
        val = opts.(field);
    else
        val = default_val;
    end
end

function Q_seg = solve_ik_chain(robot, T_seq, q_seed, cfg)
    n = numel(T_seq);
    Q_seg = zeros(n, robot.n);
    q_cur = q_seed;
    for i = 1:n
        q_cur = resolver_ik_dobot(robot, T_seq(i), q_cur, cfg);
        Q_seg(i, :) = q_cur;
    end
end

function [Q_all, phase_all] = append_segment(Q_all, phase_all, Q_seg, label)
    if isempty(Q_all)
        Q_all = Q_seg;
        phase_all = repmat({label}, size(Q_seg, 1), 1);
    else
        % Evitar duplicar el punto de union
        Q_all = [Q_all; Q_seg(2:end, :)];
        phase_all = [phase_all; repmat({label}, size(Q_seg, 1) - 1, 1)];
    end
end
