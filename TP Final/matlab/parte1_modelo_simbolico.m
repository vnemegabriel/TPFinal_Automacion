%% PARTE 1 - MODELO SIMBOLICO Y ANALISIS DE SENSIBILIDAD A ERRORES DE MEDIDA
% Construye la cadena cinematica simbolica completa del Dobot Magician E6
% (6 GDL + ventosa ES01) usando Symbolic Math Toolbox, calcula el Jacobiano
% simbolico de sensibilidad respecto a los parametros geometricos
% [d1, a2, a3, d4, d5, d6, Ltool] y cuantifica el impacto en el control
% (error de posicionamiento TCP en mm) ante errores de medicion de
% +/- 0.5 mm, +/- 1.0 mm y +/- 2.0 mm.
%
% ITBA - 22.90 Automacion Industrial - Trabajo Practico Final.

fprintf('=================================================================\n');
fprintf('  PARTE 1: MODELO SIMBOLICO Y SENSIBILIDAD GEOMETRICA\n');
fprintf('=================================================================\n\n');

cfg = config_dobot_e6();
[robot, cfg] = crear_modelo_dobot(cfg);

%% 1. Definicion de variables simbolicas y cadena DH simbolica
syms q1 q2 q3 q4 q5 q6 real
syms d1 a2 a3 d4 d5 d6 Ltool real

q_sym      = [q1, q2, q3, q4, q5, q6];
params_sym = [d1, a2, a3, d4, d5, d6, Ltool];
param_names = {'d_1', 'a_2', 'a_3', 'd_4', 'd_5', 'd_6', 'L_{tool}'};

% Funcion auxiliar simbolica para matriz DH estandar
dh_sym = @(th, d, a, al) [ ...
    cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
    sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
          0,          sin(al),          cos(al),         d;
          0,                0,                0,         1 ];

% Matrices simbolicas individuales (con los mismos offsets y alphas de config_dobot_e6)
T01 = dh_sym(q1 + sym(0),      d1, 0,   sym(pi)/2);
T12 = dh_sym(q2 + sym(pi)/2,    0, a2,  sym(0));
T23 = dh_sym(q3 + sym(0),       0, a3,  sym(0));
T34 = dh_sym(q4 + sym(pi)/2,   d4, 0,   sym(pi)/2);
T45 = dh_sym(q5 + sym(0),      d5, 0,  -sym(pi)/2);
T56 = dh_sym(q6 + sym(0),      d6, 0,   sym(0));
T_tool_sym = [eye(3), [0; 0; Ltool]; 0, 0, 0, 1];

fprintf('Calculando cinematica directa simbolica T0e = T01*...*T56*T_tool...\n');
T0e_sym = T01 * T12 * T23 * T34 * T45 * T56 * T_tool_sym;
p_sym = simplify(T0e_sym(1:3, 4), 'Steps', 15);

%% 2. Verificacion exacta contra el modelo numerico SerialLink
params_nom = [cfg.dh.d1, cfg.dh.a2, cfg.dh.a3, cfg.dh.d4, cfg.dh.d5, cfg.dh.d6, cfg.tool.L_tool_mm];
p_fun = matlabFunction(p_sym, 'Vars', {q_sym, params_sym});

p_home_sym = p_fun(cfg.q_home_rad, params_nom);
T_home_rtb = double(robot.fkine(cfg.q_home_rad));
err_sym_rtb = norm(p_home_sym - T_home_rtb(1:3, 4));
fprintf('Verificacion simbolica vs SerialLink en Home: error = %.3e mm\n', err_sym_rtb);
assert(err_sym_rtb < 1e-9, 'El modelo simbolico no coincide con SerialLink!');

%% 3. Jacobiano simbolico de sensibilidad respecto a parametros geometricos
fprintf('Calculando Jacobiano simbolico J_param = dp / d[d1,a2,a3,d4,d5,d6,Ltool]...\n');
J_param_sym = jacobian(p_sym, params_sym);
J_param_fun = matlabFunction(J_param_sym, 'Vars', {q_sym, params_sym});

% Tambien verificar expresiones cerradas clave (por ejemplo dp/dd1 = [0; 0; 1])
fprintf('  dp / d(d1) = [%s; %s; %s]\n', ...
    char(simplify(J_param_sym(1,1))), ...
    char(simplify(J_param_sym(2,1))), ...
    char(simplify(J_param_sym(3,1))));
fprintf('  Norma simbolica ||dp / d(Ltool)|| en configuracion generica = %s\n\n', ...
    char(simplify(norm(J_param_sym(:, 7)))));

%% 4. Evaluacion en 4 poses representativas de la tarea
poses_xyz = [ ...
    T_home_rtb(1:3, 4)';                              % 1. Home
    200.0,   40.0,  20.0;                             % 2. Pick cercano (cubo en plancha)
    cfg.target_zone.center_mm(1), cfg.target_zone.center_mm(2), 20.0; % 3. Place esquina 40x40
    360.0, -100.0, 100.0                              % 4. Alcance extendido
];
pose_names = {'Home (reposo)', 'Pick cercano', 'Place (40x40)', 'Alcance extendido'};
n_poses = size(poses_xyz, 1);
n_params = numel(params_sym);

Q_eval = zeros(n_poses, cfg.dof);
Q_eval(1, :) = cfg.q_home_rad;
for i = 2:n_poses
    T_des = [cfg.R_pick, poses_xyz(i, :)'; 0 0 0 1];
    Q_eval(i, :) = resolver_ik_dobot(robot, T_des, Q_eval(i-1, :), cfg);
end

% Niveles de error de medicion geometrica a analizar [mm]
delta_levels_mm = [0.5, 1.0, 2.0];
n_levels = numel(delta_levels_mm);

sens_norm = zeros(n_poses, n_params);        % ||dp / d(param_k)|| [mm/mm]
err_rms   = zeros(n_poses, n_levels);        % Error RMS [mm]
err_worst = zeros(n_poses, n_levels);        % Error peor caso (cota L1) [mm]

fprintf('Sensibilidad individual ||dp / d(param_k)|| [mm de error TCP / mm de error de parametro]:\n');
fprintf('  Pose              |   d1   |   a2   |   a3   |   d4   |   d5   |   d6   | Ltool\n');
fprintf('  ------------------+--------+--------+--------+--------+--------+--------+-------\n');

for i = 1:n_poses
    J_num = J_param_fun(Q_eval(i, :), params_nom); % 3 x 7
    col_norms = vecnorm(J_num, 2, 1);
    sens_norm(i, :) = col_norms;

    fprintf('  %-17s | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f | %5.3f\n', ...
        pose_names{i}, col_norms(1), col_norms(2), col_norms(3), ...
        col_norms(4), col_norms(5), col_norms(6), col_norms(7));

    for j = 1:n_levels
        dp = delta_levels_mm(j);
        % Cota peor caso (suma de normas por desigualdad triangular):
        err_worst(i, j) = sum(col_norms) * dp;
        % Error RMS asumiendo errores independientes con desvio estandar dp:
        % E[||J*e||^2] = dp^2 * trace(J*J') = dp^2 * sum(col_norms.^2)
        err_rms(i, j) = sqrt(sum(col_norms.^2)) * dp;
    end
end

fprintf('\nImpacto total en error de posicionamiento TCP ||dp|| [mm]:\n');
fprintf('  Pose              |  +/-0.5 mm (RMS / Max) |  +/-1.0 mm (RMS / Max) |  +/-2.0 mm (RMS / Max)\n');
fprintf('  ------------------+------------------------+------------------------+-----------------------\n');
for i = 1:n_poses
    fprintf('  %-17s |  %5.2f mm / %5.2f mm   |  %5.2f mm / %5.2f mm   |  %5.2f mm / %5.2f mm\n', ...
        pose_names{i}, ...
        err_rms(i, 1), err_worst(i, 1), ...
        err_rms(i, 2), err_worst(i, 2), ...
        err_rms(i, 3), err_worst(i, 3));
end

fprintf('\nConclusion de control:\n');
fprintf('  - Cada parametro geometrico (d1, a2, a3, d4, d5, d6, Ltool) tiene ganancia unitaria\n');
fprintf('    (||dp/dp_k|| = 1.000 mm/mm) sobre la posicion cartesiana del TCP porque son traslaciones\n');
fprintf('    rigidas rotadas por matrices ortogonales.\n');
fprintf('  - Con 7 parametros inciertos en +/-1.0 mm, el error RMS alcanza %.2f mm (peor caso %.2f mm),\n', ...
    mean(err_rms(:, 2)), mean(err_worst(:, 2)));
fprintf('    superando en >26x la repetibilidad nominal del E6 (+/-%.1f mm) y comprometiendo el\n', ...
    cfg.repeatability);
fprintf('    apilado de cubos de 20 mm (margen de 10 mm en zona 40x40 mm si el error llega a +/-2 mm).\n');
fprintf('  - Ademas, el signo y direccion de cada error dependen de la configuracion articular q.\n');

% Analizar tambien sensibilidad por eje (X, Y, Z) en la pose de Place (40x40)
J_place = J_param_fun(Q_eval(3, :), params_nom);

%% 5. Grafico de analisis de sensibilidad
fig = figure('Name', 'Parte 1 - Sensibilidad a Errores Geometricos', ...
             'Position', [80, 80, 1280, 540], 'Visible', 'off', 'Color', 'w');

% Subplot 1: Contribucion por eje (|dpx/dpk|, |dpy/dpk|, |dpz/dpk|) en pose de apilado
subplot(1, 2, 1);
b1 = bar(abs(J_place)', 'grouped');
b1(1).FaceColor = [0.20 0.45 0.80];
b1(2).FaceColor = [0.25 0.70 0.40];
b1(3).FaceColor = [0.85 0.33 0.20];
grid on;
set(gca, 'XTickLabel', param_names, 'FontSize', 10);
xlabel('Parametro geometrico');
ylabel('| \partial p_i / \partial \theta_k |  [mm / mm]');
title('Sensibilidad direccional por eje en pose de apilado (40\times40 mm)');
legend({'Eje X', 'Eje Y', 'Eje Z'}, 'Location', 'northeast');
ylim([0 1.18]);

% Subplot 2: Error TCP total (RMS y Peor Caso) vs nivel de error de medicion
subplot(1, 2, 2);
x_pos = 1:n_levels;
rms_mean   = mean(err_rms, 1);
worst_mean = mean(err_worst, 1);
b2 = bar(x_pos, [rms_mean; worst_mean]', 'grouped');
b2(1).FaceColor = [0.15 0.55 0.78];
b2(2).FaceColor = [0.88 0.40 0.22];
hold on; grid on;
yline(cfg.repeatability, 'k--', 'LineWidth', 1.3, ...
      'Label', sprintf('Repetibilidad E6 (%.1f mm)', cfg.repeatability), ...
      'LabelHorizontalAlignment', 'left');
yline(10.0, 'r:', 'LineWidth', 1.5, ...
      'Label', 'Margen lateral zona 40\times40 (10 mm)', ...
      'LabelHorizontalAlignment', 'left');

% Etiquetas numericas sobre barras
for j = 1:n_levels
    text(j - 0.14, rms_mean(j) + 0.35, sprintf('%.2f', rms_mean(j)), ...
         'HorizontalAlignment', 'center', 'FontSize', 9, 'FontWeight', 'bold');
    text(j + 0.14, worst_mean(j) + 0.35, sprintf('%.2f', worst_mean(j)), ...
         'HorizontalAlignment', 'center', 'FontSize', 9, 'FontWeight', 'bold');
end

set(gca, 'XTick', x_pos, 'XTickLabel', {'\pm0.5 mm', '\pm1.0 mm', '\pm2.0 mm'}, 'FontSize', 10);
xlabel('Error de medicion en parametros geometricos');
ylabel('Error de posicionamiento TCP  ||\Delta p||  [mm]');
title('Impacto de errores geometricos sobre la precision del TCP');
legend({'Error RMS (7 parametros)', 'Cota peor caso (L_1)'}, 'Location', 'northwest');
ylim([0 16.5]);

sgtitle('Parte 1 - Modelo Simbolico y Sensibilidad a Errores en Medidas (Dobot Magician E6)', ...
        'FontWeight', 'bold', 'FontSize', 13);

fig_path = fullfile(cfg.fig_dir, 'parte1_sensibilidad_simbolica.png');
exportgraphics(fig, fig_path, 'Resolution', 180);
close(fig);
fprintf('\nFigura guardada: %s\n\n', fig_path);
