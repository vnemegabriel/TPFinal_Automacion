%% PARTE 1 - CARACTERIZACION DEL ROBOT DOBOT MAGICIAN E6 (RTB)
% Modelado cinematico con Peter Corke Robotics Toolbox (SerialLink),
% validacion de cinematica directa (FK) e inversa (IK), y analisis del
% espacio de trabajo alcanzable y zona operativa segura sobre la plancha
% de corte con el cuadrado de apilado de 40x40 mm.
%
% ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

fprintf('=================================================================\n');
fprintf('  PARTE 1: CARACTERIZACION DEL DOBOT MAGICIAN E6 (RTB v10.4)\n');
fprintf('=================================================================\n\n');

cfg = config_dobot_e6();
[robot, cfg] = crear_modelo_dobot(cfg);

%% 1. Mostrar tabla DH y parametros del modelo
fprintf('Modelo creado: %s (%d GDL + ventosa %s, L_tool = %.1f mm)\n', ...
    cfg.robot_name, cfg.dof, cfg.tool.name, cfg.tool.L_tool_mm);
fprintf('NOTA: Parametros DH nominales (actualizar con PositiveKin en laboratorio).\n\n');

fprintf('Tabla DH Estandar (unidades: mm y deg):\n');
fprintf('  Joint |   d [mm] |   a [mm] | alpha [deg] | offset [deg] | qlim [deg]\n');
fprintf('  ------+----------+----------+-------------+--------------+-----------------\n');
for i = 1:cfg.dof
    fprintf('   J%d   | %8.2f | %8.2f | %11.1f | %12.1f | [%6.1f, %6.1f]\n', ...
        i, cfg.dh.table(i, 1), cfg.dh.table(i, 2), ...
        rad2deg(cfg.dh.table(i, 3)), rad2deg(cfg.dh.table(i, 4)), ...
        cfg.qlim_deg(i, 1), cfg.qlim_deg(i, 2));
end
fprintf('\n');

%% 2. Verificacion de Cinematica Directa (FK) e Inversa (IK)
q_tests_deg = [ ...
      0,    0,    0,    0,    0,   0;   % Pose cero (vertical erguida)
    cfg.q_home_deg;                      % Pose de reposo (Home)
    -15,  -25,  -75,   10,   90,   0;   % Pose muestra sobre plancha
     15,  -30,  -70,   10,   90,  15;   % Pose muestra lateral
    -20,  -35,  -65,   10,   90, -20    % Pose cercana a zona de apilado
];
test_labels = {'Cero (erguido)', 'Home (reposo)', 'Muestra 1', 'Muestra 2', 'Muestra 3'};

fprintf('Validacion FK -> IK (con ikcon y semilla perturbada):\n');
fprintf('  Pose             | TCP [x, y, z] (mm)        | Err pos (mm) | Err rot (deg) | Seguro\n');
fprintf('  -----------------+---------------------------+--------------+---------------+-------\n');

max_fk_ik_pos_err = 0;
max_fk_ik_rot_err = 0;

for k = 1:size(q_tests_deg, 1)
    q_ref = deg2rad(q_tests_deg(k, :));
    T_ref = robot.fkine(q_ref);
    T_ref_mat = double(T_ref);
    p_ref = T_ref_mat(1:3, 4);

    % Resolver IK partiendo de una semilla ligeramente perturbada
    q_seed = q_ref + deg2rad([5, -5, 5, -5, 5, -5]);
    q_seed = max(min(q_seed, cfg.qlim_rad(:, 2)'), cfg.qlim_rad(:, 1)');
    q_sol = resolver_ik_dobot(robot, T_ref, q_seed, cfg);

    T_sol = double(robot.fkine(q_sol));
    pos_err = norm(T_sol(1:3, 4) - p_ref);
    R_err = T_ref_mat(1:3, 1:3)' * T_sol(1:3, 1:3);
    cos_ang = max(-1, min(1, (trace(R_err) - 1) / 2));
    rot_err_deg = rad2deg(acos(cos_ang));

    max_fk_ik_pos_err = max(max_fk_ik_pos_err, pos_err);
    max_fk_ik_rot_err = max(max_fk_ik_rot_err, rot_err_deg);

    [ok_lim, ~] = verificar_limites_seguros(q_ref, T_ref_mat, cfg);
    fprintf('  %-16s | [%7.2f, %7.2f, %7.2f] | %12.4e | %13.4e | %s\n', ...
        test_labels{k}, p_ref(1), p_ref(2), p_ref(3), pos_err, rot_err_deg, string(ok_lim));
end

fprintf('\nError maximo round-trip FK->IK: %.4e mm | %.4e deg\n\n', ...
    max_fk_ik_pos_err, max_fk_ik_rot_err);

%% 3. Analisis del Espacio de Trabajo Alcanzable (Monte Carlo)
rng(42); % Semilla fija para reproducibilidad
N_samples = 6000;

% Muestreo uniforme dentro de limites articulares oficiales
Q_rand = zeros(N_samples, cfg.dof);
for i = 1:cfg.dof
    q_min = cfg.qlim_rad(i, 1);
    q_max = cfg.qlim_rad(i, 2);
    Q_rand(:, i) = q_min + (q_max - q_min) * rand(N_samples, 1);
end

% Evaluacion rapida de FK (exactamente identica a SerialLink.fkine)
P_ws = zeros(N_samples, 3);
dh_d      = cfg.dh.table(:, 1);
dh_a      = cfg.dh.table(:, 2);
dh_alpha  = cfg.dh.table(:, 3);
dh_offset = cfg.dh.table(:, 4);
ca = cos(dh_alpha);
sa = sin(dh_alpha);
T_tool = cfg.tool.T_tool;

for k = 1:N_samples
    T = eye(4);
    for i = 1:cfg.dof
        th = Q_rand(k, i) + dh_offset(i);
        ct = cos(th);
        st = sin(th);
        Ai = [ct, -st*ca(i),  st*sa(i), dh_a(i)*ct;
              st,  ct*ca(i), -ct*sa(i), dh_a(i)*st;
               0,     sa(i),     ca(i), dh_d(i);
               0,         0,         0, 1];
        T = T * Ai;
    end
    T = T * T_tool;
    P_ws(k, :) = T(1:3, 4)';
end

% Verificacion cruzada contra robot.fkine en 5 muestras aleatorias
max_mc_diff = 0;
for idx = [1, 100, 1500, 3000, N_samples]
    T_rtb = double(robot.fkine(Q_rand(idx, :)));
    max_mc_diff = max(max_mc_diff, norm(T_rtb(1:3, 4)' - P_ws(idx, :)));
end
assert(max_mc_diff < 1e-9, 'Discrepancia entre FK rapida y SerialLink.fkine');

% Filtrar puntos sobre la mesa (z >= 0)
idx_above = P_ws(:, 3) >= cfg.z_table_mm;
P_above = P_ws(idx_above, :);
r_xy_ws = hypot(P_above(:, 1), P_above(:, 2));

fprintf('Espacio de trabajo (Monte Carlo, N = %d muestras):\n', N_samples);
fprintf('  Puntos sobre la mesa (z >= 0 mm): %d (%.1f%%)\n', ...
    size(P_above, 1), 100 * size(P_above, 1) / N_samples);
fprintf('  Rango X [mm]: [%.1f, %.1f]\n', min(P_above(:, 1)), max(P_above(:, 1)));
fprintf('  Rango Y [mm]: [%.1f, %.1f]\n', min(P_above(:, 2)), max(P_above(:, 2)));
fprintf('  Rango Z [mm]: [%.1f, %.1f]\n', min(P_above(:, 3)), max(P_above(:, 3)));
fprintf('  Radio horizontal maximo observado: %.1f mm\n', max(r_xy_ws));

% Verificar que las 4 esquinas de la plancha y la zona 40x40 son alcanzables
% con orientacion vertical de pick & place (Z_tcp = -Z0)
corners_check = [ ...
    cfg.mat.x_range_mm(1), cfg.mat.y_range_mm(1), 20;
    cfg.mat.x_range_mm(2), cfg.mat.y_range_mm(1), 20;
    cfg.mat.x_range_mm(1), cfg.mat.y_range_mm(2), 20;
    cfg.mat.x_range_mm(2), cfg.mat.y_range_mm(2), 20;
    cfg.target_zone.center_mm(1), cfg.target_zone.center_mm(2), 20;
    cfg.target_zone.center_mm(1), cfg.target_zone.center_mm(2), 60 ...
];
corner_names = {'Plancha (Xmin,Ymin)', 'Plancha (Xmax,Ymin)', ...
                'Plancha (Xmin,Ymax)', 'Plancha (Xmax,Ymax)', ...
                'Zona 40x40 (cubo 1)', 'Zona 40x40 (cubo 3)'};
fprintf('\nVerificacion de alcanzabilidad con ventosa vertical (Z_tcp = -Z0):\n');
q_seed = cfg.q_home_rad;
for k = 1:size(corners_check, 1)
    T_des = [cfg.R_pick, corners_check(k, :)'; 0 0 0 1];
    [q_ik, err_mm] = resolver_ik_dobot(robot, T_des, q_seed, cfg);
    T_chk = double(robot.fkine(q_ik));
    [ok_c, ~] = verificar_limites_seguros(q_ik, T_chk, cfg);
    fprintf('  %-22s [%6.1f,%6.1f,%5.1f] mm -> err = %.4f mm | seguro = %s\n', ...
        corner_names{k}, corners_check(k, 1), corners_check(k, 2), ...
        corners_check(k, 3), err_mm, string(ok_c));
end

%% 4. Grafico 3D y vista superior del espacio de trabajo + zona operativa segura
fig = figure('Name', 'Parte 1 - Espacio de Trabajo Dobot Magician E6', ...
             'Position', [80, 80, 1280, 560], 'Visible', 'off', 'Color', 'w');

% --- Subplot 1: Vista 3D ---
subplot(1, 2, 1);
hold on; grid on; axis equal;
scatter3(P_above(:, 1), P_above(:, 2), P_above(:, 3), 5, P_above(:, 3), ...
         'filled', 'MarkerFaceAlpha', 0.25);
colormap(parula);
cb = colorbar;
cb.Label.String = 'Altura Z [mm]';

% Dibujar plancha de corte (z = 0)
mx = cfg.mat.x_range_mm;
my = cfg.mat.y_range_mm;
mz = cfg.mat.z_mm;
patch([mx(1) mx(2) mx(2) mx(1)], [my(1) my(1) my(2) my(2)], [mz mz mz mz], ...
      [0.2 0.65 0.35], 'FaceAlpha', 0.45, 'EdgeColor', [0.1 0.4 0.2], 'LineWidth', 1.8);

% Dibujar zona de apilado 40x40 mm
tc = cfg.target_zone.corner_mm;
ts = cfg.target_zone.size_mm;
patch([tc(1) tc(1)+ts(1) tc(1)+ts(1) tc(1)], ...
      [tc(2) tc(2) tc(2)+ts(2) tc(2)+ts(2)], [mz+1 mz+1 mz+1 mz+1], ...
      [0.9 0.2 0.2], 'FaceAlpha', 0.75, 'EdgeColor', 'k', 'LineWidth', 1.5);

% Dibujar caja cartesiana segura (wireframe)
sb = cfg.safe_box_mm;
bx = sb(1, :); by = sb(2, :); bz = sb(3, :);
edges_x = [bx(1) bx(2) bx(2) bx(1) bx(1); bx(1) bx(2) bx(2) bx(1) bx(1)];
edges_y = [by(1) by(1) by(2) by(2) by(1); by(1) by(1) by(2) by(2) by(1)];
edges_z = [bz(1)*ones(1,5); bz(2)*ones(1,5)];
plot3(edges_x(1,:), edges_y(1,:), edges_z(1,:), 'b--', 'LineWidth', 1.2);
plot3(edges_x(2,:), edges_y(2,:), edges_z(2,:), 'b--', 'LineWidth', 1.2);
for c = 1:4
    plot3([edges_x(1,c) edges_x(2,c)], [edges_y(1,c) edges_y(2,c)], ...
          [edges_z(1,c) edges_z(2,c)], 'b--', 'LineWidth', 1.2);
end

% Dibujar postura Home del robot (eslabones)
T_chain = zeros(3, cfg.dof + 2);
T_cur = eye(4);
T_chain(:, 1) = [0; 0; 0];
for i = 1:cfg.dof
    th = cfg.q_home_rad(i) + dh_offset(i);
    ct = cos(th); st = sin(th);
    Ai = [ct, -st*ca(i),  st*sa(i), dh_a(i)*ct;
          st,  ct*ca(i), -ct*sa(i), dh_a(i)*st;
           0,     sa(i),     ca(i), dh_d(i);
           0,         0,         0, 1];
    T_cur = T_cur * Ai;
    T_chain(:, i+1) = T_cur(1:3, 4);
end
T_cur = T_cur * T_tool;
T_chain(:, end) = T_cur(1:3, 4);
plot3(T_chain(1,:), T_chain(2,:), T_chain(3,:), 'k-o', ...
      'LineWidth', 2.8, 'MarkerSize', 5, 'MarkerFaceColor', [0.95 0.65 0.1]);

xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]');
title('Espacio de Trabajo 3D y Zona Operativa Segura');
legend({'Nube alcanzable (z \ge 0)', 'Plancha de corte', 'Zona apilado 40\times40 mm', ...
        'Caja segura', '', '', '', '', '', 'Robot en Home'}, ...
        'Location', 'northeast', 'FontSize', 8);
view(38, 28);
xlim([-500 550]); ylim([-550 550]); zlim([0 650]);

% --- Subplot 2: Vista superior XY ---
subplot(1, 2, 2);
hold on; grid on; axis equal;
scatter(P_above(:, 1), P_above(:, 2), 4, [0.65 0.80 0.95], 'filled', 'MarkerFaceAlpha', 0.35);

th_c = linspace(0, 2*pi, 200);
plot(cfg.reach_max_mm * cos(th_c), cfg.reach_max_mm * sin(th_c), ...
     'k--', 'LineWidth', 1.4);
patch(cfg.blind_rad_mm * cos(th_c), cfg.blind_rad_mm * sin(th_c), ...
      [0.85 0.85 0.85], 'FaceAlpha', 0.8, 'EdgeColor', [0.3 0.3 0.3], 'LineWidth', 1.2);

% Plancha de corte
rectangle('Position', [mx(1), my(1), diff(mx), diff(my)], ...
          'FaceColor', [0.2 0.65 0.35 0.45], 'EdgeColor', [0.1 0.4 0.2], 'LineWidth', 1.8);
% Caja segura XY
rectangle('Position', [bx(1), by(1), diff(bx), diff(by)], ...
          'EdgeColor', 'b', 'LineStyle', '--', 'LineWidth', 1.5);
% Zona 40x40 mm
rectangle('Position', [tc(1), tc(2), ts(1), ts(2)], ...
          'FaceColor', [0.9 0.2 0.2 0.8], 'EdgeColor', 'k', 'LineWidth', 1.5);
% Base y TCP Home
plot(0, 0, 'ks', 'MarkerSize', 9, 'MarkerFaceColor', 'k');
plot(T_chain(1, end), T_chain(2, end), 'rp', 'MarkerSize', 11, 'MarkerFaceColor', 'y');

xlabel('X [mm]'); ylabel('Y [mm]');
title('Vista Superior (Plano XY) - Envolvente y Celda de Trabajo');
legend({'Puntos alcanzables', sprintf('Alcance nominal (R = %d mm)', cfg.reach_max_mm), ...
        sprintf('Zona ciega (R = %d mm)', cfg.blind_rad_mm), ...
        'Base robot', 'TCP en Home'}, 'Location', 'northwest', 'FontSize', 8);
xlim([-500 520]); ylim([-500 500]);

sgtitle('Parte 1 - Caracterizacion Cinematica y Espacio de Trabajo (Dobot Magician E6)', ...
        'FontWeight', 'bold', 'FontSize', 13);

fig_path = fullfile(cfg.fig_dir, 'parte1_espacio_trabajo.png');
exportgraphics(fig, fig_path, 'Resolution', 180);
close(fig);
fprintf('\nFigura guardada: %s\n\n', fig_path);
