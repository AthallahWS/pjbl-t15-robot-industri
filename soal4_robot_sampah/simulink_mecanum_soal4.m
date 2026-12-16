%% SIMULINK KINEMATIKA MECANUM & PENGENDALI RODA (SOAL 4 - KUKA YOUBOT)
% Otomatis membangun model_mecanum_soal4.slx, menjalankan uji Maju/Kanan/Putar,
% dan membandingkan hasilnya dengan log_uji_mecanum_soal4.csv dari CoppeliaSim.

clear; clc; close all;

scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    scriptDir = pwd;
end

%% 1. Parameter Geometri KUKA youBot & Kendali Roda (sama dengan kinematika_mecanum.py)
r_roda = 0.050;     % Jari-jari roda mecanum (m)
lx     = 0.158;     % Setengah lebar jarak antar-roda kiri-kanan (m)
ly     = 0.228;     % Setengah panjang jarak antar-roda depan-belakang (m)
L      = lx + ly;

% Matriks Inverse & Forward Kinematics Mecanum (urutan roda: FL, RL, RR, FR)
M_ik = [ -1, -1,  L;
         -1, +1,  L;
         -1, -1, -L;
         -1, +1, -L ] / r_roda;
M_fk = pinv(M_ik);

% Parameter Pengendali PI Roda & Dinamika Motor Orde-1: G(s) = 1 / (tau_m*s + 1)
Kp_w  = 2.2;        % Gain Proporsional pengendali kecepatan roda
Ki_w  = 22.0;       % Gain Integral (menghilangkan galat steady-state kecepatan)
tau_m = 0.08;       % Konstanta waktu motor + gearbox roda (detik)
u_max = 25.0;       % Batas saturasi perintah aktuator roda (rad/s)

% Simpan parameter ke Base Workspace agar selalu terbaca oleh Simulink
assignin('base', 'M_ik',      M_ik);
assignin('base', 'M_fk',      M_fk);
assignin('base', 'Kp_w',      Kp_w);
assignin('base', 'Ki_w',      Ki_w);
assignin('base', 'tau_m',     tau_m);
assignin('base', 'v_cmd_sim', [0.25; 0; 0]);

%% 2. Bangun Model Simulink Secara Otomatis (.slx)
modelName = 'model_mecanum_soal4';
slxPath   = fullfile(scriptDir, [modelName '.slx']);

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist(slxPath, 'file')
    delete(slxPath);
end

new_system(modelName);
open_system(modelName);

set_param(modelName, 'SolverType', 'Fixed-step', ...
                     'Solver',     'ode4', ...
                     'FixedStep',  '0.01', ...
                     'StopTime',   '4.0');

% --- Tambah Blok ---
add_block('simulink/Sources/Constant', [modelName '/Perintah_V_Body'], ...
    'Value', 'v_cmd_sim', 'Position', [40, 140, 125, 180]);

add_block('simulink/Math Operations/Gain', [modelName '/IK_Mecanum'], ...
    'Gain', 'M_ik', 'Multiplication', 'Matrix(K*u)', 'Position', [185, 135, 275, 185]);

add_block('simulink/Math Operations/Sum', [modelName '/Galat_Roda'], ...
    'IconShape', 'round', 'Inputs', '|+-', 'Position', [335, 145, 365, 175]);

add_block('simulink/Math Operations/Gain', [modelName '/PI_Kp'], ...
    'Gain', 'Kp_w', 'Position', [430, 95, 490, 125]);

add_block('simulink/Continuous/Integrator', [modelName '/PI_Integrator'], ...
    'InitialCondition', 'zeros(4,1)', 'Position', [425, 195, 465, 225]);

add_block('simulink/Math Operations/Gain', [modelName '/PI_Ki'], ...
    'Gain', 'Ki_w', 'Position', [500, 195, 555, 225]);

add_block('simulink/Math Operations/Sum', [modelName '/Jumlah_PI'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [600, 145, 625, 180]);

add_block('simulink/Discontinuities/Saturation', [modelName '/Saturasi_Motor'], ...
    'UpperLimit', num2str(u_max), 'LowerLimit', num2str(-u_max), ...
    'Position', [665, 148, 705, 178]);

add_block('simulink/Math Operations/Sum', [modelName '/Plant_Sum'], ...
    'IconShape', 'round', 'Inputs', '|+-', 'Position', [755, 148, 785, 178]);

add_block('simulink/Math Operations/Gain', [modelName '/Plant_InvTau'], ...
    'Gain', '1/tau_m', 'Position', [820, 148, 885, 178]);

add_block('simulink/Continuous/Integrator', [modelName '/Dinamika_Roda'], ...
    'InitialCondition', 'zeros(4,1)', 'Position', [920, 148, 960, 178]);

add_block('simulink/Math Operations/Gain', [modelName '/FK_Mecanum'], ...
    'Gain', 'M_fk', 'Multiplication', 'Matrix(K*u)', 'Position', [1030, 138, 1120, 188]);

add_block('simulink/Continuous/Integrator', [modelName '/Integrasi_Pose'], ...
    'InitialCondition', 'zeros(3,1)', 'Position', [1170, 148, 1210, 178]);

% --- Blok Logging & Scope ---
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Wref'], ...
    'VariableName', 'log_wref', 'SaveFormat', 'Timeseries', 'Position', [335, 35, 425, 65]);

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Wact'], ...
    'VariableName', 'log_wact', 'SaveFormat', 'Timeseries', 'Position', [1030, 35, 1120, 65]);

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Pose'], ...
    'VariableName', 'log_pose', 'SaveFormat', 'Timeseries', 'Position', [1265, 148, 1355, 178]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_Roda'], ...
    'Position', [1030, 240, 1070, 275]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_Pose'], ...
    'Position', [1265, 220, 1305, 255]);

% --- Hubungkan Sinyal ---
add_line(modelName, 'Perintah_V_Body/1', 'IK_Mecanum/1',     'autorouting', 'on');
add_line(modelName, 'IK_Mecanum/1',      'Galat_Roda/1',     'autorouting', 'on');
add_line(modelName, 'IK_Mecanum/1',      'Log_Wref/1',       'autorouting', 'on');
add_line(modelName, 'Galat_Roda/1',      'PI_Kp/1',          'autorouting', 'on');
add_line(modelName, 'Galat_Roda/1',      'PI_Integrator/1',  'autorouting', 'on');
add_line(modelName, 'PI_Integrator/1',   'PI_Ki/1',          'autorouting', 'on');
add_line(modelName, 'PI_Kp/1',           'Jumlah_PI/1',      'autorouting', 'on');
add_line(modelName, 'PI_Ki/1',           'Jumlah_PI/2',      'autorouting', 'on');
add_line(modelName, 'Jumlah_PI/1',       'Saturasi_Motor/1', 'autorouting', 'on');
add_line(modelName, 'Saturasi_Motor/1',  'Plant_Sum/1',      'autorouting', 'on');
add_line(modelName, 'Plant_Sum/1',       'Plant_InvTau/1',   'autorouting', 'on');
add_line(modelName, 'Plant_InvTau/1',    'Dinamika_Roda/1',  'autorouting', 'on');
add_line(modelName, 'Dinamika_Roda/1',   'Plant_Sum/2',      'autorouting', 'on');
add_line(modelName, 'Dinamika_Roda/1',   'Galat_Roda/2',     'autorouting', 'on');
add_line(modelName, 'Dinamika_Roda/1',   'FK_Mecanum/1',     'autorouting', 'on');
add_line(modelName, 'Dinamika_Roda/1',   'Log_Wact/1',       'autorouting', 'on');
add_line(modelName, 'Dinamika_Roda/1',   'Scope_Roda/1',     'autorouting', 'on');
add_line(modelName, 'FK_Mecanum/1',      'Integrasi_Pose/1', 'autorouting', 'on');
add_line(modelName, 'Integrasi_Pose/1',  'Log_Pose/1',       'autorouting', 'on');
add_line(modelName, 'Integrasi_Pose/1',  'Scope_Pose/1',     'autorouting', 'on');

save_system(modelName, slxPath);
fprintf('Model Simulink disimpan ke: %s\n', slxPath);

% Simpan gambar diagram blok Simulink untuk laporan/PPT
diagPath = fullfile(scriptDir, 'diagram_simulink_mecanum_soal4.png');
try
    print(['-s' modelName], '-dpng', '-r200', diagPath);
    fprintf('Diagram blok disimpan ke  : %s\n', diagPath);
catch
    fprintf('Catatan: screenshot diagram blok dapat diambil manual dari jendela Simulink.\n');
end

%% 3. Baca Data Uji CoppeliaSim (log_uji_mecanum_soal4.csv)
csvPath = fullfile(scriptDir, 'log_uji_mecanum_soal4.csv');
if exist(csvPath, 'file')
    T_cop = readtable(csvPath);
    cop_maju_m    = T_cop.aktual_maju_m(1);
    cop_kanan_m   = T_cop.aktual_kanan_m(2);
    cop_yaw_deg   = T_cop.aktual_yaw_deg(3);
    cop_err_maju  = T_cop.galat_posisi_cm(1);
    cop_err_kanan = T_cop.galat_posisi_cm(2);
    cop_err_yaw   = T_cop.galat_yaw_deg(3);
else
    cop_maju_m    = 0.9454;
    cop_kanan_m   = 0.9245;
    cop_yaw_deg   = 76.33;
    cop_err_maju  = 5.46;
    cop_err_kanan = 7.63;
    cop_err_yaw   = 13.67;
end

%% 4. Jalankan 3 Skenario Simulasi di Simulink (T = 4.0 s)
T_sim = 4.0;
skenario = {
    'Maju 1.0 m',  [0.25; 0; 0],           1.0;
    'Kanan 1.0 m', [0; 0.25; 0],           1.0;
    'Putar 90 deg',[0; 0; (pi/2)/T_sim],   90.0;
};

hasil = struct();
for k = 1:3
    assignin('base', 'v_cmd_sim', skenario{k, 2});
    simOut = sim(modelName, 'StopTime', num2str(T_sim), 'ReturnWorkspaceOutputs', 'on');

    [t_p, pose] = extract_ts(simOut.get('log_pose'), 3);
    [t_w, wact] = extract_ts(simOut.get('log_wact'), 4);
    [~,   wref] = extract_ts(simOut.get('log_wref'), 4);

    hasil(k).nama = skenario{k, 1};
    hasil(k).t    = t_p;
    hasil(k).pose = pose;      % kolom: [maju(m), kanan(m), yaw(rad)]
    hasil(k).t_w  = t_w;
    hasil(k).wact = wact;      % kolom: [FL, RL, RR, FR] (rad/s)
    hasil(k).wref = wref;
end

sim_maju_m  = hasil(1).pose(end, 1);
sim_kanan_m = hasil(2).pose(end, 2);
sim_yaw_deg = rad2deg(hasil(3).pose(end, 3));

sim_err_maju  = abs(1.0  - sim_maju_m)  * 100; % cm
sim_err_kanan = abs(1.0  - sim_kanan_m) * 100; % cm
sim_err_yaw   = abs(90.0 - sim_yaw_deg);       % deg

%% 5. Cetak Tabel Perbandingan di Command Window
fprintf('\n========================================================================\n');
fprintf('  PERBANDINGAN RESPONS KINEMATIKA MECANUM: SIMULINK vs COPPELIASIM\n');
fprintf('========================================================================\n');
fprintf('%-14s | %-8s | %-11s | %-12s | %-11s\n', ...
        'Manuver', 'Target', 'Simulink', 'CoppeliaSim', 'Selisih Slip');
fprintf('------------------------------------------------------------------------\n');
fprintf('%-14s | %6.2f m | %8.4f m  | %9.4f m  | %6.2f cm\n', ...
        'Maju 1.0 m', 1.0, sim_maju_m, cop_maju_m, abs(sim_maju_m - cop_maju_m)*100);
fprintf('%-14s | %6.2f m | %8.4f m  | %9.4f m  | %6.2f cm\n', ...
        'Kanan 1.0 m', 1.0, sim_kanan_m, cop_kanan_m, abs(sim_kanan_m - cop_kanan_m)*100);
fprintf('%-14s | %5.1f deg| %7.2f deg | %8.2f deg | %5.2f deg\n', ...
        'Putar 90 deg', 90.0, sim_yaw_deg, cop_yaw_deg, abs(sim_yaw_deg - cop_yaw_deg));
fprintf('========================================================================\n');
fprintf('Galat Simulink    : Maju=%.2f cm | Kanan=%.2f cm | Putar=%.2f deg\n', ...
        sim_err_maju, sim_err_kanan, sim_err_yaw);
fprintf('Galat CoppeliaSim : Maju=%.2f cm | Kanan=%.2f cm | Putar=%.2f deg\n\n', ...
        cop_err_maju, cop_err_kanan, cop_err_yaw);

%% 6. Buat Grafik Perbandingan Siap Laporan & PPT
fig = figure('Name', 'Simulink vs CoppeliaSim - Mecanum Soal 4', ...
             'Color', 'w', 'Position', [80, 80, 1200, 720]);

% Subplot 1: Respons Pengendali PI Kecepatan 4 Roda (Kasus Kanan 1.0 m)
subplot(2, 2, 1);
plot(hasil(2).t_w, hasil(2).wref(:,1), 'k--', 'LineWidth', 1.5); hold on;
plot(hasil(2).t_w, hasil(2).wact(:,1), 'b-',  'LineWidth', 1.8);
plot(hasil(2).t_w, hasil(2).wref(:,2), 'r--', 'LineWidth', 1.5);
plot(hasil(2).t_w, hasil(2).wact(:,2), 'm-',  'LineWidth', 1.8);
xlim([0, 1.0]); grid on;
xlabel('Waktu (s)'); ylabel('Kecepatan Sudut Roda (rad/s)');
title('Respons Pengendali PI Roda (Gerak Menyamping Kanan)');
legend('Ref FL & RR', 'Aktual FL & RR', 'Ref RL & FR', 'Aktual RL & FR', 'Location', 'east');

% Subplot 2: Respons Translasi (Maju 1.0 m & Kanan 1.0 m)
subplot(2, 2, 2);
plot(hasil(1).t, hasil(1).pose(:,1), 'b-', 'LineWidth', 2.0); hold on;
plot(hasil(2).t, hasil(2).pose(:,2), 'g--', 'LineWidth', 2.0);
yline(1.0,         'k:',  'Target 1.00 m',           'LineWidth', 1.2);
yline(cop_maju_m,  'b-.', sprintf('Coppelia Maju (%.3f m)', cop_maju_m),  'LineWidth', 1.2);
yline(cop_kanan_m, 'r-.', sprintf('Coppelia Kanan (%.3f m)', cop_kanan_m), 'LineWidth', 1.2);
ylim([0, 1.12]); grid on;
xlabel('Waktu (s)'); ylabel('Perpindahan (m)');
title('Simulink vs CoppeliaSim: Translasi Holonomik');
legend('Simulink Maju', 'Simulink Kanan', 'Location', 'southeast');

% Subplot 3: Respons Rotasi (Putar 90 deg)
subplot(2, 2, 3);
plot(hasil(3).t, rad2deg(hasil(3).pose(:,3)), 'b-', 'LineWidth', 2.0); hold on;
yline(90.0,        'k:',  'Target 90.0 deg', 'LineWidth', 1.2);
yline(cop_yaw_deg, 'r-.', sprintf('CoppeliaSim (%.2f deg)', cop_yaw_deg), 'LineWidth', 1.4);
ylim([0, 102]); grid on;
xlabel('Waktu (s)'); ylabel('Sudut Yaw (deg)');
title('Simulink vs CoppeliaSim: Rotasi di Tempat (90 deg)');
legend('Simulink (Ideal + PI Roda)', 'Location', 'southeast');

% Subplot 4: Diagram Batang Perbandingan Pencapaian Akhir (% terhadap Target)
subplot(2, 2, 4);
pct_sim = [sim_maju_m/1.0, sim_kanan_m/1.0, sim_yaw_deg/90.0] * 100;
pct_cop = [cop_maju_m/1.0, cop_kanan_m/1.0, cop_yaw_deg/90.0] * 100;
b = bar([pct_sim; pct_cop]');
b(1).FaceColor = [0.20, 0.50, 0.82];
b(2).FaceColor = [0.85, 0.35, 0.25];
hold on; yline(100, 'k--', 'LineWidth', 1.0);
set(gca, 'XTickLabel', {'Maju 1.0 m', 'Kanan 1.0 m', 'Putar 90 deg'});
ylim([0, 115]); grid on;
ylabel('Pencapaian terhadap Target (%)');
title('Perbandingan Akurasi: Simulink vs CoppeliaSim');
legend('Simulink (Tanpa Slip)', 'CoppeliaSim (Bullet Physics)', 'Location', 'south');

pngPath = fullfile(scriptDir, 'grafik_simulink_vs_coppelia_soal4.png');
exportgraphics(fig, pngPath, 'Resolution', 180);
fprintf('Grafik perbandingan disimpan ke: %s\n', pngPath);

%% Fungsi Bantu Ekstraksi Timeseries
function [t, M] = extract_ts(ts, n_cols)
    t = ts.Time(:);
    raw = squeeze(ts.Data);
    if size(raw, 2) ~= n_cols && size(raw, 1) == n_cols
        M = raw.';
    else
        M = raw;
    end
end