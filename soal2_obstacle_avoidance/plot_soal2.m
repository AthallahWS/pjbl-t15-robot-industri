clear; clc; close all;

logDir = 'logs';

%% 1. GRAFIK REKAP 10 SKENARIO (Waktu, Lintasan, Jarak Aman Min)
rekap = readtable(fullfile(logDir, 'rekap_10_skenario_20261213_222433.csv'));

f1 = figure('Name', 'Rekap 10 Skenario', 'Position', [100, 100, 1000, 700]);
try, theme(f1, 'light'); catch, set(f1, 'Color', 'w'); end

subplot(3,1,1);
bar(rekap.Skenario, rekap.Waktu_s, 'FaceColor', [0.2 0.5 0.8]);
ylabel('Waktu (s)'); title('Performa 10 Skenario Uji (APF + Bug2 | SET A)');
grid on; xticks(1:10);

subplot(3,1,2);
bar(rekap.Skenario, rekap.Lintasan_m, 'FaceColor', [0.3 0.7 0.4]);
ylabel('Lintasan (m)'); grid on; xticks(1:10);

subplot(3,1,3);
bar(rekap.Skenario, rekap.Jarak_Aman_Min_m, 'FaceColor', [0.9 0.6 0.2]);
hold on;
yline(0.14, 'r--', 'Batas Tabrakan (0.14 m)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xlabel('Nomor Skenario'); ylabel('Jarak Min (m)');
grid on; xticks(1:10);

exportgraphics(f1, fullfile(logDir, 'grafik_1_rekap_10_skenario.png'), 'Resolution', 300);

%% 2. PERBANDINGAN PARAMETER SET A vs SET B (Skenario 1)
setA = readtable(fullfile(logDir, 'run_s1_APF_BUG2_SET_A_20261213_222416.csv'));
setB = readtable(fullfile(logDir, 'run_s1_APF_BUG2_SET_B_20261213_222421.csv'));

f2 = figure('Name', 'Perbandingan SET A vs SET B', 'Position', [150, 150, 1050, 440]);
try, theme(f2, 'light'); catch, set(f2, 'Color', 'w'); end

subplot(1,2,1);
plot(setA.x, setA.y, 'b-', 'LineWidth', 1.8); hold on;
plot(setB.x, setB.y, 'r--', 'LineWidth', 1.8);
plot([1.5 0.0 -1.5], [0.3 1.6 1.4], 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
xlabel('X (m)'); ylabel('Y (m)'); title('Lintasan Robot: SET A vs SET B');
legend('SET A (Konservatif)', 'SET B (Agresif)', 'Target', 'Location', 'best');
axis equal; grid on;

subplot(1,2,2);
plot(setA.t, setA.min_sonar_dist, 'b-', 'LineWidth', 1.5); hold on;
plot(setB.t, setB.min_sonar_dist, 'r--', 'LineWidth', 1.5);
yline(0.14, 'r:', 'Batas Tabrakan (0.14 m)', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xlabel('Waktu (s)'); ylabel('Jarak Sonar Min (m)');
title('Jarak Aman Minimum terhadap Waktu');
legend('SET A', 'SET B', 'Location', 'northeast'); grid on;

exportgraphics(f2, fullfile(logDir, 'grafik_2_perbandingan_setA_setB.png'), 'Resolution', 300);

%% 3. LINTASAN & KECEPATAN RODA SKENARIO 10 (U-TRAP SUCCESS)
s10 = readtable(fullfile(logDir, 'skenario_10_SET_A_20261213_222433.csv'));

f3 = figure('Name', 'Skenario 10 U-Trap', 'Position', [200, 100, 1050, 460]);
try, theme(f3, 'light'); catch, set(f3, 'Color', 'w'); end

subplot(1,2,1);
plot(s10.x, s10.y, 'b-', 'LineWidth', 1.8); hold on;
rectangle('Position', [0.30, -0.60, 0.10, 1.20], 'FaceColor', [0.5 0.5 0.5]);
rectangle('Position', [-0.35, 0.50, 0.70, 0.10], 'FaceColor', [0.5 0.5 0.5]);
rectangle('Position', [-0.35, -0.60, 0.70, 0.10], 'FaceColor', [0.5 0.5 0.5]);
plot([1.5 0.0 -1.5], [0.3 1.6 1.4], 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot(s10.x(1), s10.y(1), 'ks', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
xlabel('X (m)'); ylabel('Y (m)'); title('Lintasan Lolos Jebakan U (Skenario 10)');
legend('Lintasan P3DX', 'Target', 'Start', 'Location', 'southoutside', 'Orientation', 'horizontal');
axis equal; grid on;

subplot(1,2,2);
plot(s10.t, s10.w_left, 'b-', 'LineWidth', 1.2); hold on;
plot(s10.t, s10.w_right, 'r-', 'LineWidth', 1.2);
xlabel('Waktu (s)'); ylabel('Kecepatan Sudut Roda (rad/s)');
title('Kecepatan Roda Kiri & Kanan (Skenario 10)');
legend('\omega_{kiri}', '\omega_{kanan}', 'Location', 'northeast'); grid on;

exportgraphics(f3, fullfile(logDir, 'grafik_3_utrap_skenario10.png'), 'Resolution', 300);
disp('Selesai! 3 grafik putih (300 DPI) tersimpan di folder logs/');