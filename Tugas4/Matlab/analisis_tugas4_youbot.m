%% ANALISIS TUGAS 4 - KUKA youBot PENGAMBIL SAMPAH
% Analisis berdasarkan CSV keluaran program Python + CoppeliaSim.
% Jalankan dari folder yang sama dengan file CSV.
clear; clc; close all;

S = readtable('sessions.csv');
T = readtable('trash_results.csv');
P = readtable('picks.csv');
C = readtable('camera.csv');
K = readtable('calibration.csv');
H = readtable('collisions.csv');

% Gunakan sesi unik; CSV yang diberikan dapat berisi baris duplikat.
S = unique(S,'rows','stable');
T = unique(T,'rows','stable');
P = unique(P,'rows','stable');
C = unique(C,'rows','stable');
K = unique(K,'rows','stable');
H = unique(H,'rows','stable');

fprintf('\n===== RINGKASAN SESI =====\n');
disp(S(:,{'session','route','detect','n_trash','in_bin','pct_in_bin', ...
    'time_s','path_m','collisions','route_nn_m','route_2opt_m'}));

fprintf('\n===== HASIL OBJEK =====\n');
disp(T(:,{'trash','final_state','picked','in_bin','attempts','first_try_success'}));

% Ringkasan KPI
n = height(T);
kpi = table( ...
    n, sum(T.picked), sum(T.in_bin), 100*mean(T.in_bin), ...
    mean(P.success)*100, mean(P.tip_dist_mm,'omitnan'), ...
    S.time_s(1), S.path_m(1), S.collisions(1), ...
    'VariableNames',{'JumlahSampah','BerhasilDiambil','MasukTempatSampah', ...
    'PersenMasukTempatSampah','PersenPickSuccessPerPercobaan', ...
    'RataRataJarakTip_mm','WaktuSesi_s','PanjangLintasan_m','JumlahTabrakan'});
disp(kpi);
writetable(kpi,'kpi_tugas4_matlab.csv');

% Plot hasil status sampah
figure('Name','Hasil pemilahan','Color','w');
bar(categorical({'Diambil','Masuk tempat sampah','Tidak masuk'}), ...
    [sum(T.picked),sum(T.in_bin),sum(~logical(T.in_bin))]);
ylabel('Jumlah objek'); grid on; title('Hasil Pengambilan Sampah');

% Plot titik awal dan akhir objek (bukan jejak lintasan robot)
figure('Name','Posisi awal dan akhir sampah','Color','w');
plot(T.initial_x,T.initial_y,'bo','MarkerFaceColor','b'); hold on;
plot(T.final_x,T.final_y,'rx','MarkerSize',9,'LineWidth',1.8);
for i=1:height(T)
    text(T.initial_x(i),T.initial_y(i), " "+string(T.trash(i)),'FontSize',8);
end
axis equal; grid on; xlabel('X (m)'); ylabel('Y (m)');
legend('Posisi awal objek','Posisi akhir objek','Location','best');
title('Posisi awal dan akhir objek - bukan lintasan base');

% Kamera: akurasi posisi hanya untuk baris yang memiliki deteksi.
validCam = isfinite(C.err_mean_mm);
if any(validCam)
    figure('Name','Galat kamera','Color','w');
    bar(categorical(string(C.tag(validCam))),C.err_mean_mm(validCam));
    ylabel('Galat rata-rata (mm)'); grid on; title('Galat estimasi posisi kamera');
end

% Kalibrasi base: bandingkan perintah 0.1 m terhadap perpindahan aktual.
figure('Name','Kalibrasi base','Color','w');
bar(categorical({'Maju','Samping'}),[K.fwd(1),K.side(1)]);
hold on; yline(0.1,'--');
ylabel('Perpindahan terukur (m)'); grid on;
title('Kalibrasi translasi base (target 0.1 m)');

% Perbandingan panjang rute NN vs 2-opt dari satu sesi.
figure('Name','Perbandingan rute','Color','w');
bar(categorical({'Nearest Neighbor','2-opt'}),[S.route_nn_m(1),S.route_2opt_m(1)]);
ylabel('Panjang rute perencana (m)'); grid on;
title('Estimasi panjang rute pada sesi tercatat');

fprintf('\nCatatan interpretasi:\n');
fprintf('- Persentase sukses dihitung dari record objek pada trash_results.csv.\n');
fprintf('- Pick success per percobaan bukan independen dari log program.\n');
fprintf('- CSV yang disediakan tidak memuat motion_trace.csv; lintasan aktual base tidak dapat direkonstruksi.\n');
fprintf('- Hasil 1 sesi tidak cukup untuk menyimpulkan 2-opt selalu lebih baik dari NN.\n');
