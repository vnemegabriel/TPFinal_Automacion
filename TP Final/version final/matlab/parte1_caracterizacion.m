%% PARTE 1: Caracterizacion DH (URDF), Espacio de Trabajo y Modelo Simbolico
clear; clc; close all;
[robot, cfg, urdf_robot] = dobot_e6();
fig_dir = fullfile(fileparts(mfilename('fullpath')), 'figuras');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

fprintf('=== DOBOT MAGICIAN E6 (URDF + Robotics Toolbox) ===\n');
disp(robot);

%% 1. Verificacion FK contra el URDF oficial (sin tool)
if ~isempty(urdf_robot)
    rng(42);
    err_urdf = zeros(1, 5);
    robot_flange = SerialLink(robot.links, 'name', 'E6_flange');
    for k = 1:5
        q = (rand(1,6) - 0.5) * 2;
        Tu = getTransform(urdf_robot, q, 'Link6', 'base_link');
        Ts = double(robot_flange.fkine(q));
        err_urdf(k) = norm(Tu(1:3,4)*1000 - Ts(1:3,4));
    end
    fprintf('Error FK SerialLink vs URDF oficial (5 poses): max = %.4f mm\n', max(err_urdf));
else
    fprintf('URDF no disponible: se omite verificacion cruzada con importrobot.\n');
end

%% 2. Verificacion FK -> IK en posicion de reposo y pose de trabajo
T_home = double(robot.fkine(cfg.q_home));
q_ik   = robot.ikine(T_home, 'q0', cfg.q_home + 0.05, 'tol', 1e-8);
Ts_ik  = double(robot.fkine(q_ik));
fprintf('q_home TCP = [%.1f, %.1f, %.1f] mm | Z_tcp = [%.2f, %.2f, %.2f] | FK->IK err = %.2e mm\n', ...
    T_home(1:3,4), T_home(1:3,3), norm(T_home(1:3,4) - Ts_ik(1:3,4)));

%% 3. Espacio de trabajo 3D y zona segura de operacion
N = 5000;
Q = cfg.qlim_safe(:,1)' + rand(N,6) .* (cfg.qlim_safe(:,2) - cfg.qlim_safe(:,1))';
P = zeros(N, 3);
for i = 1:N
    T = double(robot.fkine(Q(i,:)));
    P(i,:) = T(1:3,4)';
end
r_xy = hypot(P(:,1), P(:,2));
safe_mask = P(:,3) >= cfg.z_min & P(:,3) <= 350 & ...
            r_xy >= cfg.r_min_mm & r_xy <= cfg.r_max_mm & ...
            P(:,1) >= cfg.mat_x(1) & P(:,1) <= cfg.mat_x(2) & ...
            P(:,2) >= cfg.mat_y(1) & P(:,2) <= cfg.mat_y(2);

f1 = figure('Visible', 'off', 'Position', [100 100 1000 500]);
subplot(1,2,1); hold on; grid on; view(35, 25);
scatter3(P(:,1), P(:,2), P(:,3), 4, [0.75 0.82 0.9], 'filled', 'DisplayName', 'Alcanzable');
scatter3(P(safe_mask,1), P(safe_mask,2), P(safe_mask,3), 12, [0.1 0.65 0.3], 'filled', 'DisplayName', 'Zona segura');
% Mesa de corte y cuadrado objetivo 4x4 cm
mx = cfg.mat_x; my = cfg.mat_y; z0 = cfg.z_table;
patch([mx(1) mx(2) mx(2) mx(1)], [my(1) my(1) my(2) my(2)], [z0 z0 z0 z0], ...
      [0.2 0.5 0.3], 'FaceAlpha', 0.25, 'DisplayName', 'Mesa de corte');
tc = cfg.target_center; hs = cfg.target_sq_mm/2;
patch([tc(1)-hs tc(1)+hs tc(1)+hs tc(1)-hs], [tc(2)-hs tc(2)-hs tc(2)+hs tc(2)+hs], ...
      [z0+1 z0+1 z0+1 z0+1], [0.9 0.2 0.2], 'FaceAlpha', 0.6, 'DisplayName', 'Zona apilado 4x4 cm');
xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]'); title('Espacio de Trabajo 3D'); legend('Location','best');

subplot(1,2,2); hold on; grid on; axis equal;
scatter(P(P(:,3)>=0,1), P(P(:,3)>=0,2), 4, [0.75 0.82 0.9], 'filled');
rectangle('Position', [mx(1), my(1), diff(mx), diff(my)], 'EdgeColor', [0.1 0.5 0.2], 'LineWidth', 2);
patch([tc(1)-hs tc(1)+hs tc(1)+hs tc(1)-hs], [tc(2)-hs tc(2)-hs tc(2)+hs tc(2)+hs], ...
      [0.9 0.2 0.2], 'EdgeColor', 'r', 'FaceAlpha', 0.35, 'LineWidth', 1.5);
th = linspace(0, 2*pi, 100);
plot(cfg.r_min_mm*cos(th), cfg.r_min_mm*sin(th), 'k--');
plot(cfg.r_max_mm*cos(th), cfg.r_max_mm*sin(th), 'b--');
xlabel('X [mm]'); ylabel('Y [mm]'); title('Vista Superior (XY) y Limites Seguros');
exportgraphics(f1, fullfile(fig_dir, 'parte1_espacio_trabajo.png'), 'Resolution', 150);
close(f1);

%% 4. Modelo simbolico con medidas genericas y sensibilidad a errores
syms q1 q2 q3 q4 q5 q6 d1 a2 a3 d4 d5 d6 Ltool real
dh_sym = @(th, d, a, al) [
    cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
    sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
    0,        sin(al),          cos(al),         d;
    0,        0,                0,               1
];
T_sym = dh_sym(q1 - pi/2, d1, 0,  sym(pi)/2) * ...
        dh_sym(q2 + pi/2, 0,  a2, 0)         * ...
        dh_sym(q3,        0,  a3, 0)         * ...
        dh_sym(q4 + pi/2, d4, 0,  sym(pi)/2) * ...
        dh_sym(q5,        d5, 0, -sym(pi)/2) * ...
        dh_sym(q6,        d6, 0,  0)         * ...
        [eye(3), [0; 0; Ltool]; 0 0 0 1];

p_sym  = T_sym(1:3, 4);
params = [d1, a2, a3, d4, d5, d6, Ltool];
J_param = jacobian(p_sym, params);

% Validar modelo simbolico contra SerialLink
p = cfg.dh;
vals_p = [p.d1, p.a2, p.a3, p.d4, p.d5, p.d6, p.Ltool];
p_num  = double(subs(p_sym, [q1 q2 q3 q4 q5 q6 params], [cfg.q_home vals_p]));
fprintf('Discrepancia simbolico vs SerialLink: %.2e mm\n', norm(p_num - T_home(1:3,4)));

% Evaluar impacto de errores de medicion (+/-0.5, +/-1.0, +/-2.0 mm) en pose de trabajo
J_num = double(subs(J_param, [q1 q2 q3 q4 q5 q6 params], [cfg.q_home vals_p]));
sens_param = vecnorm(J_num, 2, 1);
errs = [0.5, 1.0, 2.0];
rms_e = zeros(size(errs)); max_e = zeros(size(errs));
fprintf('\n--- Impacto de errores en medidas geometricas ---\n');
for i = 1:numel(errs)
    e = errs(i);
    rms_e(i) = sqrt(sum((sens_param * e).^2));
    max_e(i) = sum(sens_param * e);
    fprintf('Error +/-%.1f mm por parametro -> TCP RMS = %.2f mm | Peor caso = %.2f mm\n', e, rms_e(i), max_e(i));
end

f2 = figure('Visible', 'off', 'Position', [100 100 900 400]);
subplot(1,2,1);
bar(abs(J_num)', 'grouped'); grid on;
set(gca, 'XTickLabel', {'d1','a2','a3','d4','d5','d6','L_{tool}'});
ylabel('|dp / dp_k| [mm/mm]'); title('Sensibilidad por Eje y Parametro'); legend('X','Y','Z');

subplot(1,2,2);
bar(errs, [rms_e; max_e]'); grid on;
xlabel('Error por parametro [mm]'); ylabel('Error TCP [mm]');
title('Error Total en el Efector Final'); legend('RMS','Peor caso','Location','northwest');
exportgraphics(f2, fullfile(fig_dir, 'parte1_sensibilidad_simbolica.png'), 'Resolution', 150);
close(f2);
fprintf('Parte 1 finalizada. Figuras guardadas en %s\n', fig_dir);
