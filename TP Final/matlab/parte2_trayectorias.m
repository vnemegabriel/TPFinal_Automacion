%% PARTE 2 - CONTROL DE TRAYECTORIAS Y EVASION DE OBSTACULOS
% Define la posicion de reposo q_home, un punto inicial P_ini sobre la
% plancha de corte, un punto final P_fin en la zona de apilado 40x40 mm y
% un obstaculo intermedio. Planifica una trayectoria segura mediante
% via-points en el plano z_safe con ctraj/jtraj e IK continua, valida
% limites, colisiones y manipulabilidad, y grafica la trayectoria 3D y los
% perfiles articulares q(t), qd(t), qdd(t).
%
% ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

fprintf('=================================================================\n');
fprintf('  PARTE 2: PLANIFICACION DE TRAYECTORIA Y EVASION DE OBSTACULOS\n');
fprintf('=================================================================\n\n');

cfg = config_dobot_e6();
[robot, cfg] = crear_modelo_dobot(cfg);

%% 1. Definicion de puntos y obstaculo intermedio
P_ini = [190.0,  60.0, 20.0];                                % Punto de toma sobre plancha
P_fin = [cfg.target_zone.center_mm(1), cfg.target_zone.center_mm(2), 20.0]; % Centro zona 40x40 mm

% Obstaculo virtual sobre la mesa justo en la linea recta entre P_ini y P_fin
obs.name  = 'Obstaculo_Mesa';
obs.x_lim = [240.0, 290.0];
obs.y_lim = [-80.0, -20.0];
obs.z_lim = [  0.0,  85.0]; % 85 mm de altura -> z_safe = 130 mm lo supera con 45 mm de despeje

opts = struct();
opts.q_start      = cfg.q_home_rad;
opts.z_safe       = cfg.z_safe_mm;
opts.obstacles    = obs;
opts.n_vert       = 25;
opts.n_horiz      = 45;
opts.n_home       = 45;
opts.dt           = 0.05;
opts.include_home = true;

fprintf('Planificando ciclo completo: Home -> P_ini [%.0f,%.0f,%.0f] -> P_fin [%.0f,%.0f,%.0f] -> Home\n', ...
    P_ini(1), P_ini(2), P_ini(3), P_fin(1), P_fin(2), P_fin(3));
fprintf('Plano de seguridad: z_safe = %.1f mm | Obstaculo Z max = %.1f mm\n', ...
    opts.z_safe, obs.z_lim(2));

traj = planificar_trayectoria_segura(robot, P_ini, P_fin, cfg, opts);

%% 2. Reporte de validacion
fprintf('\nResultados de validacion de trayectoria:\n');
fprintf('  Total de muestras      : %d (duracion %.2f s, dt = %.2f s)\n', ...
    numel(traj.t), traj.t(end), traj.dt);
fprintf('  Violaciones/colisiones : %d (valida = %s)\n', ...
    traj.n_violations, string(traj.valid));
fprintf('  Vel. articular maxima  : %.2f deg/s (limite datasheet: %.1f deg/s)\n', ...
    traj.max_qd_deg_s, cfg.qd_max_deg_s);
fprintf('  Manipulabilidad minima : %.3e (umbral: %.1e)\n', ...
    traj.min_manip, cfg.manip_min);
if ~traj.valid
    for k = 1:min(5, numel(traj.violations))
        fprintf('  [!] %s\n', traj.violations{k});
    end
end
assert(traj.valid, 'La trayectoria planificada presenta colisiones o violaciones!');

%% 3. Figura 1: Trayectoria 3D con plancha, zona 40x40 y obstaculo
fig1 = figure('Name', 'Parte 2 - Trayectoria 3D Segura', ...
              'Position', [80, 80, 960, 640], 'Visible', 'off', 'Color', 'w');
hold on; grid on; axis equal;

% Plancha de corte
mx = cfg.mat.x_range_mm;
my = cfg.mat.y_range_mm;
mz = cfg.mat.z_mm;
patch([mx(1) mx(2) mx(2) mx(1)], [my(1) my(1) my(2) my(2)], [mz mz mz mz], ...
      [0.2 0.65 0.35], 'FaceAlpha', 0.35, 'EdgeColor', [0.1 0.4 0.2], 'LineWidth', 1.5);

% Zona 40x40 mm
tc = cfg.target_zone.corner_mm;
ts = cfg.target_zone.size_mm;
patch([tc(1) tc(1)+ts(1) tc(1)+ts(1) tc(1)], ...
      [tc(2) tc(2) tc(2)+ts(2) tc(2)+ts(2)], [mz+0.5 mz+0.5 mz+0.5 mz+0.5], ...
      [0.9 0.2 0.2], 'FaceAlpha', 0.7, 'EdgeColor', 'k', 'LineWidth', 1.4);

% Obstaculo 3D
draw_box_3d(obs.x_lim, obs.y_lim, obs.z_lim, [0.85 0.45 0.15], 0.65);

% Plano seguro z_safe (semitransparente)
patch([mx(1) mx(2) mx(2) mx(1)], [my(1) my(1) my(2) my(2)], ...
      cfg.z_safe_mm * ones(1, 4), [0.2 0.5 0.9], 'FaceAlpha', 0.10, ...
      'EdgeColor', [0.2 0.5 0.9], 'LineStyle', ':');

% Trayectoria cartesiana TCP
plot3(traj.P_xyz(:, 1), traj.P_xyz(:, 2), traj.P_xyz(:, 3), ...
      'b-', 'LineWidth', 2.4);

% Puntos clave
T_home = double(robot.fkine(cfg.q_home_rad));
p_home = T_home(1:3, 4)';
plot3(p_home(1), p_home(2), p_home(3), 'ko', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
plot3(P_ini(1), P_ini(2), P_ini(3), 'gs', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
plot3(P_fin(1), P_fin(2), P_fin(3), 'rd', 'MarkerSize', 9, 'MarkerFaceColor', 'r');
plot3(traj.viapoints_xyz(2:3, 1), traj.viapoints_xyz(2:3, 2), traj.viapoints_xyz(2:3, 3), ...
      'b^', 'MarkerSize', 8, 'MarkerFaceColor', 'c');

% Linea recta directa (sin evasion) solo como referencia visual punteada
plot3([P_ini(1) P_fin(1)], [P_ini(2) P_fin(2)], [P_ini(3) P_fin(3)], ...
      'r--', 'LineWidth', 1.2);

xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]');
title('Parte 2 - Trayectoria Cartesiana Segura con Evasion de Obstaculo');
legend({'Plancha de corte', 'Zona apilado 40\times40 mm', 'Obstaculo (colisionable)', ...
        sprintf('Plano seguro z_{safe} = %d mm', cfg.z_safe_mm), ...
        'Trayectoria TCP validada', 'Home', 'P_{ini}', 'P_{fin}', 'Via-points', ...
        'Linea directa (colisiona)'}, 'Location', 'northeastoutside', 'FontSize', 8);
view(35, 28);
xlim([100 410]); ylim([-220 140]); zlim([0 260]);

fig1_path = fullfile(cfg.fig_dir, 'parte2_trayectoria_3d.png');
exportgraphics(fig1, fig1_path, 'Resolution', 180);
close(fig1);

%% 4. Figura 2: Perfiles articulares q(t), qd(t), qdd(t)
fig2 = figure('Name', 'Parte 2 - Perfiles Articulares', ...
              'Position', [80, 80, 1100, 760], 'Visible', 'off', 'Color', 'w');
colors = lines(cfg.dof);
j_labels = {'J1', 'J2', 'J3', 'J4', 'J5', 'J6'};

subplot(3, 1, 1);
hold on; grid on;
for j = 1:cfg.dof
    plot(traj.t, rad2deg(traj.Q(:, j)), 'LineWidth', 1.6, 'Color', colors(j, :));
end
ylabel('Posicion q(t) [deg]');
title('Posiciones Articulares');
legend(j_labels, 'Orientation', 'horizontal', 'Location', 'best');

subplot(3, 1, 2);
hold on; grid on;
for j = 1:cfg.dof
    plot(traj.t, rad2deg(traj.Qd(:, j)), 'LineWidth', 1.6, 'Color', colors(j, :));
end
yline(cfg.qd_max_deg_s, 'r--', 'LineWidth', 1.0);
yline(-cfg.qd_max_deg_s, 'r--', 'LineWidth', 1.0);
ylabel('Velocidad q_d(t) [deg/s]');
title('Velocidades Articulares (lineas rojas: limite \pm120 deg/s)');

subplot(3, 1, 3);
hold on; grid on;
for j = 1:cfg.dof
    plot(traj.t, rad2deg(traj.Qdd(:, j)), 'LineWidth', 1.5, 'Color', colors(j, :));
end
xlabel('Tiempo [s]');
ylabel('Aceleracion q_{dd}(t) [deg/s^2]');
title('Aceleraciones Articulares');

sgtitle('Parte 2 - Perfiles Articulares de la Trayectoria Segura (Dobot Magician E6)', ...
        'FontWeight', 'bold', 'FontSize', 13);

fig2_path = fullfile(cfg.fig_dir, 'parte2_perfiles_articulares.png');
exportgraphics(fig2, fig2_path, 'Resolution', 180);
close(fig2);

fprintf('\nFiguras guardadas:\n  - %s\n  - %s\n\n', fig1_path, fig2_path);

function draw_box_3d(xl, yl, zl, col, alpha_val)
    % Dibuja una caja 3D AABB con 6 caras usando patch
    V = [xl(1) yl(1) zl(1);
         xl(2) yl(1) zl(1);
         xl(2) yl(2) zl(1);
         xl(1) yl(2) zl(1);
         xl(1) yl(1) zl(2);
         xl(2) yl(1) zl(2);
         xl(2) yl(2) zl(2);
         xl(1) yl(2) zl(2)];
    F = [1 2 3 4;
         5 6 7 8;
         1 2 6 5;
         2 3 7 6;
         3 4 8 7;
         4 1 5 8];
    patch('Vertices', V, 'Faces', F, 'FaceColor', col, ...
          'FaceAlpha', alpha_val, 'EdgeColor', 'k', 'LineWidth', 1.0);
end
