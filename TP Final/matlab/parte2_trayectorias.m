%% PARTE 2: Control de Trayectorias sin Colisiones + Simulacion Pick & Place (3 cubos 2x2x2 cm)
clear; clc; close all;
[robot, cfg] = dobot_e6();
fig_dir = fullfile(fileparts(mfilename('fullpath')), 'figuras');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

% Orientacion vertical de la ventosa (Z_tcp hacia abajo) tomada de q_home
T_home = double(robot.fkine(cfg.q_home));
R_down = T_home(1:3, 1:3);
pose_down = @(x, y, z) [R_down, [x; y; z]; 0 0 0 1];

%% 1. Trayectoria punto a punto con evasion de obstaculo (Parte 2)
P_ini = [200,  70, 20];
P_fin = [310, -70, 20];
obs   = [230, 280, -30, 30, 0, 85]; % Caja obstaculo [xmin xmax ymin ymax zmin zmax]

wps_p2 = {
    T_home,                                     'jtraj';
    pose_down(P_ini(1), P_ini(2), cfg.z_safe),  'jtraj';
    pose_down(P_ini(1), P_ini(2), P_ini(3)),    'ctraj';
    pose_down(P_ini(1), P_ini(2), cfg.z_safe),  'ctraj';
    pose_down(P_fin(1), P_fin(2), cfg.z_safe),  'jtraj';
    pose_down(P_fin(1), P_fin(2), P_fin(3)),    'ctraj';
    pose_down(P_fin(1), P_fin(2), cfg.z_safe),  'ctraj';
    T_home,                                     'jtraj'
};
[Q2, P2, viol2, min_s2] = ejecutar_secuencia(robot, wps_p2, cfg.q_home, cfg, obs, 25);

dt = 0.05;
t2 = (0:size(Q2,1)-1) * dt;
qd2 = [zeros(1,6); diff(rad2deg(Q2))/dt];
vmax2 = max(abs(qd2(:)));
fprintf('Parte 2 (evasion obstaculo): %d muestras | violaciones = %d | vel max = %.1f deg/s (lim %.0f) | min sigma(J) = %.3f\n', ...
    size(Q2,1), viol2, vmax2, cfg.vmax_deg_s, min_s2);

f1 = figure('Visible', 'off', 'Position', [100 100 1050 450]);
subplot(1,2,1); hold on; grid on; view(35, 25);
plot3(P2(:,1), P2(:,2), P2(:,3), 'b-', 'LineWidth', 2, 'DisplayName', 'Trayectoria TCP');
scatter3(P_ini(1), P_ini(2), P_ini(3), 70, 'g', 'filled', 'DisplayName', 'P_{ini}');
scatter3(P_fin(1), P_fin(2), P_fin(3), 70, 'r', 'filled', 'DisplayName', 'P_{fin}');
dibujar_caja(obs, [0.85 0.3 0.2], 0.45);
xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]'); title('Evasion de Obstaculo (Parte 2)'); legend('Location','best');

subplot(1,2,2); hold on; grid on;
plot(t2, rad2deg(Q2), 'LineWidth', 1.3);
xlabel('Tiempo [s]'); ylabel('Angulo articular [deg]'); title('Perfiles Articulares q(t)');
legend('J1','J2','J3','J4','J5','J6','Location','best');
exportgraphics(f1, fullfile(fig_dir, 'parte2_trayectorias.png'), 'Resolution', 150);
close(f1);

%% 2. Simulacion Pick & Place de 3 cubos (2x2x2 cm) apilados en esquina 4x4 cm
bloques = [190, 80; 245, 10; 210, -75]; % Posiciones aleatorias (mm) sobre la mesa de corte
tc = cfg.target_center;
h  = cfg.block_mm;

wps_pp = {T_home, 'jtraj'};
for i = 1:3
    bx = bloques(i,1); by = bloques(i,2);
    z_pick  = cfg.z_table + h;
    z_place = cfg.z_table + i * h;
    seg = {
        pose_down(bx, by, cfg.z_safe),    'jtraj';
        pose_down(bx, by, z_pick),        'ctraj';
        pose_down(bx, by, cfg.z_safe),    'ctraj';
        pose_down(tc(1), tc(2), cfg.z_safe), 'jtraj';
        pose_down(tc(1), tc(2), z_place),    'ctraj';
        pose_down(tc(1), tc(2), cfg.z_safe), 'ctraj'
    };
    wps_pp = [wps_pp; seg]; %#ok<AGROW>
end
wps_pp = [wps_pp; {T_home, 'jtraj'}];

[Qpp, Ppp, viol_pp, min_spp] = ejecutar_secuencia(robot, wps_pp, cfg.q_home, cfg, [], 25);
qd_pp = [zeros(1,6); diff(rad2deg(Qpp))/dt];
fprintf('Simulacion Pick & Place (3 cubos -> torre %.0f mm): %d muestras | violaciones = %d | vel max = %.1f deg/s | min sigma(J) = %.3f\n', ...
    3*h, size(Qpp,1), viol_pp, max(abs(qd_pp(:))), min_spp);

f2 = figure('Visible', 'off', 'Position', [100 100 850 550]); hold on; grid on; view(35, 25);
mx = cfg.mat_x; my = cfg.mat_y; hs = cfg.target_sq_mm/2;
patch([mx(1) mx(2) mx(2) mx(1)], [my(1) my(1) my(2) my(2)], zeros(1,4), [0.2 0.5 0.3], 'FaceAlpha', 0.2);
patch([tc(1)-hs tc(1)+hs tc(1)+hs tc(1)-hs], [tc(2)-hs tc(2)-hs tc(2)+hs tc(2)+hs], ones(1,4), [0.9 0.2 0.2], 'FaceAlpha', 0.4);
for i = 1:3
    dibujar_caja([bloques(i,1)-10 bloques(i,1)+10 bloques(i,2)-10 bloques(i,2)+10 0 h], [0.2 0.5 0.9], 0.35);
    dibujar_caja([tc(1)-10 tc(1)+10 tc(2)-10 tc(2)+10 (i-1)*h i*h], [0.95 0.65 0.1], 0.75);
end
plot3(Ppp(:,1), Ppp(:,2), Ppp(:,3), 'k-', 'LineWidth', 1.6);
xlabel('X [mm]'); ylabel('Y [mm]'); zlabel('Z [mm]');
title('Simulacion Pick & Place: 3 Cubos (2x2x2 cm) Apilados en Zona 4x4 cm');
exportgraphics(f2, fullfile(fig_dir, 'parte2_pick_and_place.png'), 'Resolution', 150);
close(f2);
fprintf('Parte 2 finalizada. Figuras guardadas en %s\n', fig_dir);

%% --- Funciones locales compactas ---
function [Q_all, P_all, n_viol, min_sigma] = ejecutar_secuencia(robot, wps, q0, cfg, obs, n_seg)
    n_tramos = size(wps, 1) - 1;
    Q_all = zeros(n_tramos * n_seg, 6);
    P_all = zeros(n_tramos * n_seg, 3);
    n_viol = 0; min_sigma = inf; q_curr = q0; idx = 0;

    for k = 1:n_tramos
        T_ini = wps{k, 1};
        T_fin = wps{k+1, 1};
        modo  = wps{k+1, 2};

        if strcmp(modo, 'jtraj')
            q_fin = solve_ik(robot, T_fin, q_curr);
            Q_seg = jtraj(q_curr, q_fin, n_seg);
        else
            Ts = ctraj(T_ini, T_fin, n_seg);
            Q_seg = zeros(n_seg, 6);
            q_tmp = q_curr;
            for j = 1:n_seg
                q_tmp = solve_ik(robot, Ts(:,:,j), q_tmp);
                Q_seg(j,:) = q_tmp;
            end
        end

        for j = 1:n_seg
            q_next = Q_seg(j,:);
            T_now  = double(robot.fkine(q_next));
            p      = T_now(1:3, 4)';
            r_xy   = hypot(p(1), p(2));
            in_obs = ~isempty(obs) && p(1)>=obs(1) && p(1)<=obs(2) && ...
                     p(2)>=obs(3) && p(2)<=obs(4) && p(3)>=obs(5) && p(3)<=obs(6);
            bad_q  = ~all(isfinite(q_next)) || any(q_next < cfg.qlim_rad(:,1)' | q_next > cfg.qlim_rad(:,2)');
            if p(3) < cfg.z_min || r_xy < cfg.r_min_mm || r_xy > cfg.r_max_mm || in_obs || bad_q
                n_viol = n_viol + 1;
            end
            min_sigma = min(min_sigma, min(svd(robot.jacob0(q_next))));
            idx = idx + 1;
            Q_all(idx,:) = q_next;
            P_all(idx,:) = p;
        end
        q_curr = Q_seg(end,:);
    end
end

function q = solve_ik(robot, T, q0)
    q = robot.ikine(T, 'q0', q0, 'tol', 1e-6);
    if isempty(q)
        q = robot.ikcon(T, q0);
    end
end

function dibujar_caja(b, col, alpha)
    [x1,x2,y1,y2,z1,z2] = deal(b(1),b(2),b(3),b(4),b(5),b(6));
    V = [x1 y1 z1; x2 y1 z1; x2 y2 z1; x1 y2 z1; x1 y1 z2; x2 y1 z2; x2 y2 z2; x1 y2 z2];
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Vertices', V, 'Faces', F, 'FaceColor', col, 'FaceAlpha', alpha, 'EdgeColor', 'k');
end
