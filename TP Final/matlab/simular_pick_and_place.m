%% SIMULACION COMPLETA PICK-AND-PLACE: APILADO DE 3 CUBOS (20x20x20 mm)
% Simula de principio a fin la tarea completa del TP Final:
%   1. Parte desde la posicion de reposo q_home.
%   2. Recoge 3 cubos de 20x20x20 mm ubicados en posiciones arbitrarias
%      sobre la plancha de corte (simulando detecciones de vision).
%   3. Los apila secuencialmente uno sobre otro en el centro del cuadrado
%      objetivo de 40x40 mm en una esquina de la plancha:
%         - Cubo 1: z_place = z_table + 20 mm
%         - Cubo 2: z_place = z_table + 40 mm
%         - Cubo 3: z_place = z_table + 60 mm
%   4. Verifica cero colisiones, limites articulares y manipulabilidad en
%      cada instante del ciclo.
%   5. Retorna a la posicion de reposo q_home y guarda figura resumen.
%
% ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

fprintf('=================================================================\n');
fprintf('  SIMULACION COMPLETA PICK-AND-PLACE (3 CUBOS 20x20x20 mm)\n');
fprintf('=================================================================\n\n');

cfg = config_dobot_e6();
[robot, cfg] = crear_modelo_dobot(cfg);

%% 1. Posiciones arbitrarias de los 3 cubos sobre la plancha de corte [x, y] mm
% (Simulan las coordenadas devueltas por el modulo de vision por computadora)
cube_h = cfg.block_size_mm(3); % 20 mm
cubes_xy = [ ...
    185.0,   65.0;   % Cubo 1
    260.0,   15.0;   % Cubo 2
    210.0,  -95.0    % Cubo 3
];
target_xy = cfg.target_zone.center_mm; % [340, -160] mm (centro zona 40x40 mm)

fprintf('Posiciones iniciales de cubos (20x20x20 mm) sobre la plancha:\n');
for i = 1:cfg.num_blocks
    fprintf('  Cubo %d: [x = %6.1f, y = %6.1f, z_top = %4.1f] mm\n', ...
        i, cubes_xy(i, 1), cubes_xy(i, 2), cfg.z_table_mm + cube_h);
end
fprintf('Zona de apilado 40x40 mm: centro = [%.1f, %.1f] mm\n\n', ...
    target_xy(1), target_xy(2));

%% 2. Ejecutar los 3 ciclos de Pick & Place
dt = 0.05;
Q_full      = [];
P_full      = [];
suction_on  = [];   % Estado de la ventosa (0 = OFF, 1 = ON)
cube_id_log = [];   % Que cubo corresponde a cada muestra (0 = retorno a home)
total_violations = 0;
min_manip_all    = inf;

q_cur = cfg.q_home_rad;
T_home = double(robot.fkine(q_cur));
p_home = T_home(1:3, 4)';

for i = 1:cfg.num_blocks
    P_pick  = [cubes_xy(i, 1), cubes_xy(i, 2), cfg.z_table_mm + cube_h];
    P_place = [target_xy(1),   target_xy(2),   cfg.z_table_mm + i * cube_h];

    % Planificar aproximacion desde q_cur -> P_pick -> P_pick_up -> P_place_up -> P_place
    opts = struct();
    opts.q_start      = q_cur;
    opts.z_safe       = cfg.z_safe_mm;
    opts.obstacles    = [];
    opts.n_vert       = 18;
    opts.n_horiz      = 30;
    opts.dt           = dt;
    opts.include_home = false;
    opts.start_at_ini = false;

    traj_i = planificar_trayectoria_segura(robot, P_pick, P_place, cfg, opts);

    % Subir verticalmente desde P_place hasta P_place_up tras soltar el cubo
    make_T = @(p) SE3([cfg.R_pick, p(:); 0 0 0 1]);
    P_place_up = [P_place(1), P_place(2), cfg.z_safe_mm];
    T_up_seq = ctraj(make_T(P_place), make_T(P_place_up), opts.n_vert);
    Q_up = zeros(numel(T_up_seq), cfg.dof);
    P_up = zeros(numel(T_up_seq), 3);
    q_tmp = traj_i.q_end;
    for k = 1:numel(T_up_seq)
        q_tmp = resolver_ik_dobot(robot, T_up_seq(k), q_tmp, cfg);
        Q_up(k, :) = q_tmp;
        Tk = double(robot.fkine(q_tmp));
        P_up(k, :) = Tk(1:3, 4)';
        [ok_k, ~] = verificar_limites_seguros(q_tmp, Tk, cfg);
        if ~ok_k
            total_violations = total_violations + 1;
        end
    end

    % Determinar estado de ventosa (ON durante ascenso_pick, transito_seguro y descenso_place)
    suction_i = zeros(size(traj_i.Q, 1), 1);
    for k = 1:numel(traj_i.phases)
        ph = traj_i.phases{k};
        if strcmp(ph, 'ascenso_pick') || strcmp(ph, 'transito_seguro') || strcmp(ph, 'descenso_place')
            suction_i(k) = 1;
        end
    end

    % Concatenar ciclo del cubo i
    Q_cyc = [traj_i.Q; Q_up(2:end, :)];
    P_cyc = [traj_i.P_xyz; P_up(2:end, :)];
    S_cyc = [suction_i; zeros(size(Q_up, 1) - 1, 1)];
    C_cyc = i * ones(size(Q_cyc, 1), 1);

    if isempty(Q_full)
        Q_full      = Q_cyc;
        P_full      = P_cyc;
        suction_on  = S_cyc;
        cube_id_log = C_cyc;
    else
        Q_full      = [Q_full; Q_cyc(2:end, :)]; %#ok<AGROW>
        P_full      = [P_full; P_cyc(2:end, :)]; %#ok<AGROW>
        suction_on  = [suction_on; S_cyc(2:end)]; %#ok<AGROW>
        cube_id_log = [cube_id_log; C_cyc(2:end)]; %#ok<AGROW>
    end

    total_violations = total_violations + traj_i.n_violations;
    min_manip_all    = min(min_manip_all, traj_i.min_manip);
    q_cur            = Q_full(end, :);

    fprintf('  Ciclo Cubo %d: Pick [%.0f, %.0f, %.0f] -> Place [%.0f, %.0f, %.0f] mm | %d muestras | violaciones = %d\n', ...
        i, P_pick(1), P_pick(2), P_pick(3), P_place(1), P_place(2), P_place(3), ...
        size(Q_cyc, 1), traj_i.n_violations);
end

%% 3. Retorno final a q_home
Q_ret = jtraj(q_cur, cfg.q_home_rad, 20);
P_ret = zeros(size(Q_ret, 1), 3);
for k = 1:size(Q_ret, 1)
    Tk = double(robot.fkine(Q_ret(k, :)));
    P_ret(k, :) = Tk(1:3, 4)';
    [ok_k, ~] = verificar_limites_seguros(Q_ret(k, :), Tk, cfg);
    if ~ok_k
        total_violations = total_violations + 1;
    end
end
Q_full      = [Q_full; Q_ret(2:end, :)];
P_full      = [P_full; P_ret(2:end, :)];
suction_on  = [suction_on; zeros(size(Q_ret, 1) - 1, 1)];
cube_id_log = [cube_id_log; zeros(size(Q_ret, 1) - 1, 1)];

t_full = (0:size(Q_full, 1)-1)' * dt;

fprintf('\nResumen de simulacion completa:\n');
fprintf('  Muestras totales       : %d (duracion total %.2f s)\n', numel(t_full), t_full(end));
fprintf('  Colisiones/violaciones : %d\n', total_violations);
fprintf('  Manipulabilidad minima : %.3e\n', min_manip_all);
fprintf('  Altura final de torre  : %.1f mm (3 cubos apilados en zona 40x40 mm)\n', ...
    cfg.num_blocks * cube_h);
assert(total_violations == 0, 'Se detectaron colisiones o violaciones en la simulacion!');

%% 4. Grafico resumen 3D + perfil de altura Z y estado de ventosa
fig = figure('Name', 'Simulacion Completa Pick & Place (3 Cubos)', ...
             'Position', [60, 60, 1320, 580], 'Visible', 'off', 'Color', 'w');

% --- Subplot 1: Vista 3D de la celda y trayectorias ---
subplot(1, 2, 1);
hold on; grid on; axis equal;

% Plancha de corte
mx = cfg.mat.x_range_mm;
my = cfg.mat.y_range_mm;
mz = cfg.mat.z_mm;
patch([mx(1) mx(2) mx(2) mx(1)], [my(1) my(1) my(2) my(2)], [mz mz mz mz], ...
      [0.2 0.65 0.35], 'FaceAlpha', 0.30, 'EdgeColor', [0.1 0.4 0.2], 'LineWidth', 1.5);

% Zona 40x40 mm
tc = cfg.target_zone.corner_mm;
ts = cfg.target_zone.size_mm;
patch([tc(1) tc(1)+ts(1) tc(1)+ts(1) tc(1)], ...
      [tc(2) tc(2) tc(2)+ts(2) tc(2)+ts(2)], [mz+0.5 mz+0.5 mz+0.5 mz+0.5], ...
      [0.9 0.2 0.2], 'FaceAlpha', 0.55, 'EdgeColor', 'k', 'LineWidth', 1.5);

% Colores por cubo
c_cols = [0.10 0.45 0.85;
          0.90 0.50 0.10;
          0.55 0.20 0.75];

% Dibujar posiciones iniciales de los 3 cubos (contorno semitransparente) y torre apilada
half_c = cfg.block_size_mm(1) / 2;
for i = 1:cfg.num_blocks
    % Cubo en posicion inicial (fantasma)
    draw_cube(cubes_xy(i, 1) - half_c, cubes_xy(i, 2) - half_c, mz, ...
              cfg.block_size_mm, c_cols(i, :), 0.25);
    % Cubo en torre final apilada
    draw_cube(target_xy(1) - half_c, target_xy(2) - half_c, mz + (i-1)*cube_h, ...
              cfg.block_size_mm, c_cols(i, :), 0.85);
end

% Trayectorias por cubo
h_leg = gobjects(4, 1);
for i = 1:cfg.num_blocks
    idx = (cube_id_log == i);
    h_leg(i) = plot3(P_full(idx, 1), P_full(idx, 2), P_full(idx, 3), ...
                     '-', 'Color', c_cols(i, :), 'LineWidth', 2.0);
end
idx_ret = (cube_id_log == 0);
h_leg(4) = plot3(P_full(idx_ret, 1), P_full(idx_ret, 2), P_full(idx_ret, 3), ...
                 'k--', 'LineWidth', 1.6);

% Home
plot3(p_home(1), p_home(2), p_home(3), 'ko', 'MarkerSize', 9, 'MarkerFaceColor', 'y');

xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]');
title('Trayectorias 3D y Torre Final de 3 Cubos (40\times40 mm)');
legend(h_leg, {'Ciclo Cubo 1 (z=20 mm)', 'Ciclo Cubo 2 (z=40 mm)', ...
               'Ciclo Cubo 3 (z=60 mm)', 'Retorno a Home'}, ...
       'Location', 'northwest', 'FontSize', 8);
view(38, 28);
xlim([120 400]); ylim([-210 120]); zlim([0 240]);

% --- Subplot 2: Altura Z del TCP y estado de ventosa vs tiempo ---
subplot(1, 2, 2);
hold on; grid on;
% Sombrear intervalos donde la ventosa esta activada (SUCTION ON)
d_suc = diff([0; suction_on; 0]);
t_on  = find(d_suc == 1);
t_off = find(d_suc == -1) - 1;
for s = 1:numel(t_on)
    patch([t_full(t_on(s)) t_full(t_off(s)) t_full(t_off(s)) t_full(t_on(s))], ...
          [0 0 230 230], [0.85 0.94 1.0], 'EdgeColor', 'none', 'FaceAlpha', 0.7);
end

plot(t_full, P_full(:, 3), 'b-', 'LineWidth', 2.0);
yline(cfg.z_safe_mm, 'k--', 'LineWidth', 1.1, 'Label', 'z_{safe} = 130 mm');
yline(20, 'g:', 'LineWidth', 1.1, 'Label', 'Cubo 1 (20 mm)');
yline(40, 'm:', 'LineWidth', 1.1, 'Label', 'Cubo 2 (40 mm)');
yline(60, 'r:', 'LineWidth', 1.1, 'Label', 'Cubo 3 (60 mm)');

xlabel('Tiempo [s]');
ylabel('Altura TCP Z(t) [mm]');
title('Perfil de Altura TCP y Activacion de Ventosa (area sombreada = ON)');
ylim([0 230]);
xlim([0 t_full(end)]);

sgtitle('Simulacion End-to-End Pick & Place - Apilado de 3 Cubos (Dobot Magician E6)', ...
        'FontWeight', 'bold', 'FontSize', 13);

fig_path = fullfile(cfg.fig_dir, 'parte2_pick_and_place_3d.png');
exportgraphics(fig, fig_path, 'Resolution', 180);
close(fig);
fprintf('\nFigura guardada: %s\n\n', fig_path);

function draw_cube(x0, y0, z0, dims, col, alpha_val)
    dx = dims(1); dy = dims(2); dz = dims(3);
    V = [x0    y0    z0;
         x0+dx y0    z0;
         x0+dx y0+dy z0;
         x0    y0+dy z0;
         x0    y0    z0+dz;
         x0+dx y0    z0+dz;
         x0+dx y0+dy z0+dz;
         x0    y0+dy z0+dz];
    F = [1 2 3 4;
         5 6 7 8;
         1 2 6 5;
         2 3 7 6;
         3 4 8 7;
         4 1 5 8];
    patch('Vertices', V, 'Faces', F, 'FaceColor', col, ...
          'FaceAlpha', alpha_val, 'EdgeColor', 'k', 'LineWidth', 0.9);
end
