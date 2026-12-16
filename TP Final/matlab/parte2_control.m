%% PARTE 2b: Control de trayectoria por par calculado + replanificacion ante un obstaculo
% Que muestra este script (clases de trayectorias y de control):
%  1. Referencia: tramos rectos cartesianos con polinomio de 5to orden entre puntos de paso
%     (se frena en cada punto), IK cada 20 ms y spline -> q_d(t), qd_d(t), qdd_d(t).
%  2. Control por par calculado:  tau = M(q)(qdd_d + Kv*e' + Kp*e) + C(q,q')q' + G(q)
%     con Kp = wn^2 y Kv = 2*wn (error criticamente amortiguado). Se implementa con rne()
%     del modelo NOMINAL.
%  3. Planta = robot "real" con masas +20 % y una pieza de 10 g que el modelo no conoce.
%  4. A mitad del traslado la camara ve un objeto: se replanifica desde el estado actual
%     (posicion y velocidad) con un punto de paso en una esquina del objeto inflado.
%  5. Comparacion con PD + compensacion de gravedad.
% La misma simulacion esta en python/control_trayectoria.py (para verificar sin MATLAB):
%   par calculado: error articular max ~0.9 deg, error TCP max ~4 mm
%   PD + gravedad: error articular max ~5.6 deg, error TCP max ~11 mm
%   distancia minima TCP-obstaculo ~28 mm (margen 25 mm), sin colision.
% Tiempo de corrida: ~1 minuto (la dinamica directa de la RTB es lenta).
clear; clc; close all;
fig_dir = fullfile(fileparts(mfilename('fullpath')), 'figuras');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

nom    = dobot_e6_dinamica();            % modelo que usa el controlador
planta = dobot_e6_dinamica(1.2, 0.010);  % robot "real"

q_home = deg2rad([90 -25 -85 20 90 0]);
T_home = double(nom.fkine(q_home));
R_abajo = T_home(1:3,1:3);               % ventosa vertical

z_safe = 130;                            % mm (celda simulada, igual que parte2_trayectorias.m)
pieza  = [200 70 20];
pila   = [325 -105 40];                  % segunda pieza de la pila
obs    = [235 285 -45 5 0 150];          % caja del objeto extrano [x1 x2 y1 y2 z1 z2] mm
margen = 25;                             % media pieza + copa + seguridad
wn = 30; Kp = wn^2; Kv = 2*wn;

%% 1. Plan original (todavia no se ve el obstaculo)
puntos = [pieza(1:2) z_safe; pieza; pieza(1:2) z_safe; pila(1:2) z_safe; pila; pila(1:2) z_safe];
[ts0, ps0, vs0, fines] = tramos(0, T_home(1:3,4)'*1000, [0 0 0], puntos);

%% 2. La camara ve el obstaculo 0.3 s despues de empezar el traslado -> replanificar
t_det = fines(3) + 0.3;
i = find(ts0 >= t_det, 1);
via = punto_de_paso(ps0(i,:), puntos(4,:), obs, margen, z_safe);
[ts1, ps1] = tramos(ts0(i), ps0(i,:), vs0(i,:), [via; puntos(4:end,:)]);
ts = [ts0(1:i-1); ts1];
ps = [ps0(1:i-1,:); ps1];
fprintf('Obstaculo detectado en t = %.2f s, TCP en (%.0f, %.0f, %.0f) mm -> punto de paso (%.0f, %.0f)\n', ...
        t_det, ps0(i,:), via(1:2));

%% 3. Referencia articular: IK cada 20 ms + spline cubica
[Qd, QDd, QDDd] = referencia_articular(nom, R_abajo, ts, ps, q_home);
fprintf('Referencia: %d muestras, %.2f s\n', numel(ts), ts(end));

%% 4. Simulacion de los dos controladores
leyes = {'par_calculado', 'pd_gravedad'};
res = struct();
for k = 1:2
    tic;
    [Q, TAU] = simular(nom, planta, ts, Qd, QDd, QDDd, leyes{k}, Kp, Kv);
    P = zeros(numel(ts), 3);
    for j = 1:numel(ts)
        T = double(planta.fkine(Q(j,:)));
        P(j,:) = T(1:3,4)' * 1000;
    end
    desde = ts >= t_det;
    dx = max(max(obs(1) - P(desde,1), P(desde,1) - obs(2)), 0);
    dy = max(max(obs(3) - P(desde,2), P(desde,2) - obs(4)), 0);
    dist = hypot(dx, dy);
    choca = any(dist == 0 & P(desde,3) < obs(6) + 20);
    res.(leyes{k}) = struct('Q', Q, 'TAU', TAU, 'P', P);
    fprintf('%-14s error articular max = %.2f deg | error TCP max = %.1f mm | dist. min al obstaculo = %.1f mm | colision = %d | (%.0f s)\n', ...
        leyes{k}, max(abs(rad2deg(Qd(:) - Q(:)))), max(vecnorm(P - ps, 2, 2)), min(dist), choca, toc);
end

%% 5. Figuras
f = figure('Visible', 'off', 'Position', [50 50 1500 450]);
subplot(1,3,1); hold on; axis equal; grid on;
rectangle('Position', [obs(1)-margen, obs(3)-margen, obs(2)-obs(1)+2*margen, obs(4)-obs(3)+2*margen], 'EdgeColor', 'r', 'LineStyle', '--');
fill([obs(1) obs(2) obs(2) obs(1)], [obs(3) obs(3) obs(4) obs(4)], [1 .6 .6], 'EdgeColor', 'none');
plot(ps0(:,1), ps0(:,2), ':', 'Color', [.5 .5 .5]);
plot(ps(:,1), ps(:,2), 'k--');
plot(res.par_calculado.P(:,1), res.par_calculado.P(:,2), 'b');
plot(res.pd_gravedad.P(:,1), res.pd_gravedad.P(:,2), 'Color', [1 .5 0]);
plot(ps0(i,1), ps0(i,2), 'rp', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
legend({'obstaculo', 'plan original', 'plan replanificado', 'TCP par calculado', 'TCP PD+G', 'deteccion'}, 'Location', 'southwest');
xlabel('x [mm]'); ylabel('y [mm]'); title('Vista superior');
titulos = {'Error articular: par calculado', 'Error articular: PD + gravedad'};
for k = 1:2
    subplot(1,3,k+1); hold on; grid on;
    plot(ts, rad2deg(Qd - res.(leyes{k}).Q));
    xline(t_det, 'r:');
    xlabel('t [s]'); ylabel('e [deg]'); title(titulos{k}); ylim([-6 6]);
    legend('J1','J2','J3','J4','J5','J6');
end
exportgraphics(f, fullfile(fig_dir, 'parte2_control.png'), 'Resolution', 150);
close(f);
fprintf('Figura guardada en %s\n', fullfile(fig_dir, 'parte2_control.png'));

%% ===================== Funciones locales =====================
function [p, v] = quintico(p0, v0, p1, v1, tf, t)
% Polinomio de 5to orden con p, v dados en los extremos y aceleracion nula
    a3 = (20*(p1 - p0) - (8*v1 + 12*v0)*tf) / (2*tf^3);
    a4 = (30*(p0 - p1) + (14*v1 + 16*v0)*tf) / (2*tf^4);
    a5 = (12*(p1 - p0) - 6*(v1 + v0)*tf) / (2*tf^5);
    t = t(:);
    p = p0 + v0.*t + a3.*t.^3 + a4.*t.^4 + a5.*t.^5;
    v = v0 + 3*a3.*t.^2 + 4*a4.*t.^3 + 5*a5.*t.^4;
end

function [ts, ps, vs, fines] = tramos(t0, p0, v0, puntos)
% Puntos de paso (mm) -> muestras cada 2 ms; velocidad media 120 mm/s, minimo 0.6 s por tramo
    DT = 0.002; ts = []; ps = []; vs = []; fines = [];
    t = t0; pa = p0; va = v0;
    for k = 1:size(puntos, 1)
        pb = puntos(k,:);
        tf = max(0.6, norm(pb - pa) / 120);
        tt = (0:DT:tf - 1e-9)';
        [p, v] = quintico(pa, va, pb, [0 0 0], tf, tt);
        ts = [ts; t + tt]; ps = [ps; p]; vs = [vs; v]; %#ok<AGROW>
        t = t + tf; pa = pb; va = [0 0 0]; fines(end+1) = t; %#ok<AGROW>
    end
    ts = [ts; t]; ps = [ps; pa]; vs = [vs; 0 0 0];
end

function [Q, QD, QDD] = referencia_articular(robot, R_abajo, ts, ps, q0)
% IK cada 20 ms (partiendo de la solucion anterior) y spline cubica para q, q', q''
    idx = unique([1:10:numel(ts), numel(ts)]);
    Qk = zeros(numel(idx), 6); q = q0;
    for j = 1:numel(idx)
        T = [R_abajo, ps(idx(j),:)'/1000; 0 0 0 1];
        q = robot.ikine(T, 'q0', q, 'tol', 1e-10);
        Qk(j,:) = q;
    end
    Q = spline(ts(idx), Qk', ts)';
    QD = zeros(size(Q)); QDD = zeros(size(Q));
    for c = 1:6
        QD(:,c) = gradient(Q(:,c), ts);
        QDD(:,c) = gradient(QD(:,c), ts);
    end
end

function libre = segmento_libre(a, b, caja)
    s = linspace(0, 1, 200)';
    m = a + s .* (b - a);
    libre = ~any(m(:,1) >= caja(1) & m(:,1) <= caja(2) & m(:,2) >= caja(3) & m(:,2) <= caja(4));
end

function via = punto_de_paso(p, destino, obs, margen, z_safe)
% Esquina de la caja inflada que da el camino libre mas corto (vacio si la recta ya es libre)
    caja = obs(1:4) + [-margen margen -margen margen];
    via = zeros(0, 3);
    if segmento_libre(p(1:2), destino(1:2), caja), return; end
    mejor = Inf;
    for x = [caja(1)-2, caja(2)+2]
        for y = [caja(3)-2, caja(4)+2]
            e = [x y];
            if segmento_libre(p(1:2), e, caja) && segmento_libre(e, destino(1:2), caja)
                L = norm(e - p(1:2)) + norm(destino(1:2) - e);
                if L < mejor, mejor = L; via = [e z_safe]; end
            end
        end
    end
end

function [Q, TAU] = simular(nom, planta, ts, Qd, QDd, QDDd, ley, Kp, Kv)
    N = numel(ts); Q = zeros(N, 6); TAU = zeros(N, 6);
    q = Qd(1,:); qd = zeros(1, 6);
    M0 = nom.inertia(Qd(1,:));
    for k = 1:N
        e = Qd(k,:) - q; ed = QDd(k,:) - qd;
        if strcmp(ley, 'par_calculado')
            tau = nom.rne(q, qd, QDDd(k,:) + Kv*ed + Kp*e);       % M(q)v + C(q,q')q' + G(q)
        else
            tau = (M0 * (Kp*e + Kv*ed)')' + nom.gravload(q);     % PD + gravedad
        end
        Q(k,:) = q; TAU(k,:) = tau;
        qdd = planta.accel(q, qd, tau)';                         % dinamica directa
        if k < N, dt = ts(k+1) - ts(k); else, dt = 0.002; end
        qd = qd + qdd*dt;                                        % Euler semi-implicito
        q = q + qd*dt;
    end
end
