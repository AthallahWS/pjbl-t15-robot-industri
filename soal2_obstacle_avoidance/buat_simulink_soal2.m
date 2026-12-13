clear; clc; close all;

mdl = 'model_unicycle_p3dx';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);
end

%% 1. RAKIT DIAGRAM BLOK SIMULINK (UNICYCLE + GO-TO-GOAL)
new_system(mdl);
open_system(mdl);

set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', '0.05', ...
    'StopTime', '45', ...
    'ReturnWorkspaceOutputs', 'on');

% Blok Pengendali & State Target
add_block('built-in/Mux', [mdl '/Mux_In'], 'Inputs', '4', 'Position', [70 110 80 230]);
add_block('built-in/MATLABFcn', [mdl '/GoToGoal_Controller'], ...
    'MATLABFcn', 'ctrl_gotogoal_p3dx(u)', 'OutputDimensions', '3', ...
    'SampleTime', '0.05', 'Position', [130 145 290 195]);
add_block('built-in/Demux', [mdl '/Demux_Ctrl'], 'Outputs', '3', 'Position', [340 110 350 230]);
add_block('built-in/UnitDelay', [mdl '/Target_Index'], ...
    'InitialCondition', '1', 'SampleTime', '0.05', ...
    'Orientation', 'left', 'Position', [190 275 230 305]);

% Blok Kinematika Unicycle: xdot = v*cos(theta), ydot = v*sin(theta), thetadot = w
add_block('built-in/Integrator', [mdl '/Int_Theta'], 'InitialCondition', '0', 'Position', [430 245 465 275]);
add_block('built-in/Trigonometry', [mdl '/Cos_Theta'], 'Operator', 'cos', 'Position', [520 80 555 110]);
add_block('built-in/Trigonometry', [mdl '/Sin_Theta'], 'Operator', 'sin', 'Position', [520 165 555 195]);
add_block('built-in/Product', [mdl '/Prod_Vx'], 'Inputs', '**', 'Position', [610 70 645 110]);
add_block('built-in/Product', [mdl '/Prod_Vy'], 'Inputs', '**', 'Position', [610 155 645 195]);
add_block('built-in/Integrator', [mdl '/Int_X'], 'InitialCondition', '0', 'Position', [700 75 735 105]);
add_block('built-in/Integrator', [mdl '/Int_Y'], 'InitialCondition', '0', 'Position', [700 160 735 190]);

% Blok Output & Monitoring
add_block('built-in/Mux', [mdl '/Mux_Pose'], 'Inputs', '3', 'Position', [800 115 810 215]);
add_block('built-in/ToWorkspace', [mdl '/Save_Pose'], ...
    'VariableName', 'sim_pose', 'SaveFormat', 'Timeseries', 'Position', [860 125 945 155]);
add_block('built-in/Scope', [mdl '/Scope_Pose'], 'Position', [860 185 900 220]);

add_block('built-in/Mux', [mdl '/Mux_VW'], 'Inputs', '2', 'Position', [430 330 440 370]);
add_block('built-in/ToWorkspace', [mdl '/Save_VW'], ...
    'VariableName', 'sim_vw', 'SaveFormat', 'Timeseries', 'Position', [500 335 585 365]);

% Sambungkan Kabel
add_line(mdl, 'Mux_In/1', 'GoToGoal_Controller/1', 'autorouting', 'smart');
add_line(mdl, 'GoToGoal_Controller/1', 'Demux_Ctrl/1', 'autorouting', 'smart');

% v -> Prod_Vx, Prod_Vy, Mux_VW
add_line(mdl, 'Demux_Ctrl/1', 'Prod_Vx/1', 'autorouting', 'smart');
add_line(mdl, 'Demux_Ctrl/1', 'Prod_Vy/1', 'autorouting', 'smart');
add_line(mdl, 'Demux_Ctrl/1', 'Mux_VW/1', 'autorouting', 'smart');

% w -> Int_Theta, Mux_VW
add_line(mdl, 'Demux_Ctrl/2', 'Int_Theta/1', 'autorouting', 'smart');
add_line(mdl, 'Demux_Ctrl/2', 'Mux_VW/2', 'autorouting', 'smart');

% next_idx -> UnitDelay -> Mux_In
add_line(mdl, 'Demux_Ctrl/3', 'Target_Index/1', 'autorouting', 'smart');
add_line(mdl, 'Target_Index/1', 'Mux_In/4', 'autorouting', 'smart');

% theta -> Cos, Sin, Mux_Pose, Mux_In
add_line(mdl, 'Int_Theta/1', 'Cos_Theta/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Theta/1', 'Sin_Theta/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Theta/1', 'Mux_Pose/3', 'autorouting', 'smart');
add_line(mdl, 'Int_Theta/1', 'Mux_In/3', 'autorouting', 'smart');

% cos/sin -> Product -> Integrator X & Y
add_line(mdl, 'Cos_Theta/1', 'Prod_Vx/2', 'autorouting', 'smart');
add_line(mdl, 'Sin_Theta/1', 'Prod_Vy/2', 'autorouting', 'smart');
add_line(mdl, 'Prod_Vx/1', 'Int_X/1', 'autorouting', 'smart');
add_line(mdl, 'Prod_Vy/1', 'Int_Y/1', 'autorouting', 'smart');

% x, y -> Mux_Pose & feedback ke Mux_In
add_line(mdl, 'Int_X/1', 'Mux_Pose/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Y/1', 'Mux_Pose/2', 'autorouting', 'smart');
add_line(mdl, 'Int_X/1', 'Mux_In/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Y/1', 'Mux_In/2', 'autorouting', 'smart');

% Output ke Workspace & Scope
add_line(mdl, 'Mux_Pose/1', 'Save_Pose/1', 'autorouting', 'smart');
add_line(mdl, 'Mux_Pose/1', 'Scope_Pose/1', 'autorouting', 'smart');
add_line(mdl, 'Mux_VW/1', 'Save_VW/1', 'autorouting', 'smart');

save_system(mdl);

%% 2. JALANKAN SIMULINK & BACA LOG COPPELIASIM
simOut = sim(mdl);
pose_ts = simOut.get('sim_pose');
t_sl = pose_ts.Time;
P_sl = squeeze(pose_ts.Data);
if size(P_sl, 1) == 3 && size(P_sl, 2) ~= 3
    P_sl = P_sl';
end
x_sl = P_sl(:,1);
y_sl = P_sl(:,2);
yaw_sl = P_sl(:,3);

% Potong waktu diam setelah selesai di Simulink agar kurva rapi
vw_ts = simOut.get('sim_vw');
VW_sl = squeeze(vw_ts.Data);
if size(VW_sl, 1) == 2 && size(VW_sl, 2) ~= 2
    VW_sl = VW_sl';
end
active_idx = find(abs(VW_sl(:,1)) > 1e-4 | abs(VW_sl(:,2)) > 1e-4, 1, 'last');
if ~isempty(active_idx)
    end_i = min(active_idx + 2, length(t_sl));
    t_sl = t_sl(1:end_i);
    x_sl = x_sl(1:end_i);
    y_sl = y_sl(1:end_i);
    yaw_sl = yaw_sl(1:end_i);
end

cop = readtable(fullfile('logs', 'gotogoal_coppeliasim.csv'));
t_cp = cop.t_sim;
x_cp = cop.x;
y_cp = cop.y;

% Hitung panjang lintasan & galat posisi (Simulink diinterpolasi pada t CoppeliaSim)
len_sl = sum(hypot(diff(x_sl), diff(y_sl)));
len_cp = sum(hypot(diff(x_cp), diff(y_cp)));

t_max_common = min(t_sl(end), t_cp(end));
mask = t_cp <= t_max_common;
x_sl_interp = interp1(t_sl, x_sl, t_cp(mask), 'linear');
y_sl_interp = interp1(t_sl, y_sl, t_cp(mask), 'linear');
err_pos = hypot(x_cp(mask) - x_sl_interp, y_cp(mask) - y_sl_interp);

fprintf('\n=== PERBANDINGAN SIMULINK vs COPPELIASIM (GO-TO-GOAL) ===\n');
fprintf('Simulink    -> Waktu: %5.2f s | Panjang Lintasan: %5.2f m\n', t_sl(end), len_sl);
fprintf('CoppeliaSim -> Waktu: %5.2f s | Panjang Lintasan: %5.2f m\n', t_cp(end), len_cp);
fprintf('RMSE Posisi : %.4f m | Galat Maksimum: %.4f m\n', sqrt(mean(err_pos.^2)), max(err_pos));

%% 3. PLOT GRAFIK PERBANDINGAN (LATAR PUTIH 300 DPI)
f4 = figure('Name', 'Perbandingan Simulink vs CoppeliaSim', 'Position', [120, 120, 1100, 460]);
try, theme(f4, 'light'); catch, set(f4, 'Color', 'w'); end

subplot(1,2,1);
plot(x_sl, y_sl, 'b-', 'LineWidth', 2.0); hold on;
plot(x_cp, y_cp, 'r--', 'LineWidth', 1.8);
plot([1.5 -1.5 1.5], [1.0 1.5 -1.5], 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot(0, 0, 'ks', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
xlabel('X (m)'); ylabel('Y (m)');
title('Lintasan Go-to-Goal: Simulink vs CoppeliaSim');
legend('Simulink (Model Unicycle Ideal)', 'CoppeliaSim (P3DX Fisika Bullet)', 'Target', 'Start', ...
    'Location', 'southoutside', 'NumColumns', 2);
axis equal; grid on;

subplot(1,2,2);
plot(t_sl, x_sl, 'b-', 'LineWidth', 1.5); hold on;
plot(t_cp, x_cp, 'b--', 'LineWidth', 1.5);
plot(t_sl, y_sl, 'r-', 'LineWidth', 1.5);
plot(t_cp, y_cp, 'r--', 'LineWidth', 1.5);
xlabel('Waktu Simulasi (s)'); ylabel('Posisi (m)');
title('Respons Posisi X(t) dan Y(t)');
legend('X Simulink', 'X CoppeliaSim', 'Y Simulink', 'Y CoppeliaSim', 'Location', 'best');
grid on;

exportgraphics(f4, fullfile('logs', 'grafik_4_simulink_vs_coppeliasim.png'), 'Resolution', 300);
disp('Grafik 4 tersimpan di logs/grafik_4_simulink_vs_coppeliasim.png');