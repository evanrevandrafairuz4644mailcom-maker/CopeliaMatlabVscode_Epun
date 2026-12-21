%% ANALISIS_HASIL_SIMULINK_DOBOT.m
% Analisis hasil replay CSV pada Simulink + Stateflow
% Kompatibel dengan MATLAB R2022a.
%
% CARA PAKAI:
% 1. Jalankan BUILD_DOBOT_SORTING_SIMULINK_R2022A_LENGKAP.m terlebih dahulu.
% 2. Pastikan simulasi selesai dan menghasilkan objek simOut.
% 3. Simpan file ini di folder yang sama dengan model/CSV (opsional).
% 4. Buka file ini di MATLAB, lalu tekan Run.
%
% File ini TIDAK membangun ulang model dan TIDAK mengubah CSV sumber.
% Hasil analisis disimpan ke folder "hasil_analisis_simulink".

clc;
close all;

fprintf('\n============================================\n');
fprintf(' ANALISIS HASIL SIMULINK - DOBOT SORTING\n');
fprintf('============================================\n');

%% 1. Ambil output simulasi
% Prioritas: variabel timeseries di Base Workspace.
% Jika tidak ada, ambil dari objek Simulink.SimulationOutput (simOut).

sim_stateCode    = ambilSinyal('sim_stateCode');
sim_conveyorRun  = ambilSinyal('sim_conveyorRun');
sim_binCode      = ambilSinyal('sim_binCode');
sim_cycleTimeOut = ambilSinyal('sim_cycleTimeOut');
sim_attemptOut   = ambilSinyal('sim_attemptOut');
sim_speedOut     = ambilSinyal('sim_speedOut');

% Pastikan sinyal wajib tersedia
if isempty(sim_stateCode) || isempty(sim_conveyorRun) || isempty(sim_binCode)
    error(['Output wajib tidak ditemukan. Jalankan simulasi builder terlebih dahulu, ' ...
           'kemudian periksa variabel simOut dan sim_stateCode.']);
end

%% 2. Normalisasi data timeseries
[tState, state] = dataTimeseries(sim_stateCode);
[tConv, conveyor] = dataTimeseries(sim_conveyorRun);
[tBin, binCode] = dataTimeseries(sim_binCode);

% Gunakan waktu state sebagai acuan utama.
% Sinyal lain diselaraskan ke waktu state dengan interpolasi nearest.
conveyor = selaraskan(tConv, conveyor, tState);
binCode  = selaraskan(tBin, binCode, tState);

state = round(state(:));
conveyor = round(conveyor(:));
binCode = round(binCode(:));
t = tState(:);

% Buang sampel tidak valid
valid = isfinite(t) & isfinite(state) & isfinite(conveyor) & isfinite(binCode);
t = t(valid);
state = state(valid);
conveyor = conveyor(valid);
binCode = binCode(valid);

if numel(t) < 2
    error('Data simulasi terlalu sedikit untuk dianalisis.');
end

% Pastikan waktu berurutan
[t, urut] = sort(t);
state = state(urut);
conveyor = conveyor(urut);
binCode = binCode(urut);

%% 3. Pemetaan kode Stateflow
kodeState = [0; 1; 2; 3; 4; 5];
namaState = {'IDLE'; 'DETECTION'; 'PICK'; 'PLACE'; 'DONE'; 'ERROR'};

fprintf('\n--- STATUS SIMULASI ---\n');
fprintf('Jumlah sampel             : %d\n', numel(t));
fprintf('Waktu awal                : %.3f s\n', t(1));
fprintf('Waktu akhir               : %.3f s\n', t(end));
fprintf('Rentang simulasi          : %.3f s\n', t(end)-t(1));

%% 4. Hitung perpindahan status dan durasi status
% Durasi dihitung dari selang waktu antar-sampel, bukan jumlah sampel.
dt = diff(t);
durasiState = zeros(numel(kodeState),1);

for k = 1:numel(kodeState)
    idx = state(1:end-1) == kodeState(k);
    durasiState(k) = sum(dt(idx));
end

jumlahSampelState = zeros(numel(kodeState),1);
for k = 1:numel(kodeState)
    jumlahSampelState(k) = sum(state == kodeState(k));
end

% Urutan status yang sudah dikompresi (menghapus pengulangan berturut-turut)
idxChange = [true; diff(state) ~= 0];
urutanKode = state(idxChange);
urutanWaktu = t(idxChange);

% Hitung objek yang mencapai DONE: transisi masuk ke state 4
jumlahSelesai = sum(state == 4 & [true; state(1:end-1) ~= 4]);
jumlahError = sum(state == 5 & [true; state(1:end-1) ~= 5]);

fprintf('\n--- RINGKASAN STATEFLOW ---\n');
fprintf('Jumlah masuk ke DONE      : %d\n', jumlahSelesai);
fprintf('Jumlah masuk ke ERROR     : %d\n', jumlahError);

T_state = table(kodeState, namaState, jumlahSampelState, durasiState, ...
    'VariableNames', {'Kode','Status','JumlahSampel','DurasiDetik'});
disp(T_state);

T_transisi = table((1:numel(urutanKode))', urutanWaktu, urutanKode, ...
    namaKode(urutanKode), ...
    'VariableNames', {'Urutan','WaktuDetik','KodeState','NamaState'});

fprintf('\n--- URUTAN PERUBAHAN STATE ---\n');
disp(T_transisi);

%% 5. Analisis conveyor
% 0 = berhenti, 1 = berjalan (sesuai rancangan model)
durasiBerjalan = sum(dt(conveyor(1:end-1) == 1));
durasiBerhenti = sum(dt(conveyor(1:end-1) == 0));
totalDurasi = sum(dt);

persenBerjalan = 100 * durasiBerjalan / max(totalDurasi, eps);
persenBerhenti = 100 * durasiBerhenti / max(totalDurasi, eps);

fprintf('\n--- ANALISIS CONVEYOR ---\n');
fprintf('Durasi berjalan           : %.3f s (%.2f%%)\n', durasiBerjalan, persenBerjalan);
fprintf('Durasi berhenti           : %.3f s (%.2f%%)\n', durasiBerhenti, persenBerhenti);

%% 6. Analisis kode bin
% Kode bin: 0 = belum ada/idle; 1-3 = kode tujuan sesuai pemetaan model.
% Frekuensi di sini adalah jumlah sampel, bukan otomatis jumlah objek.
kodeBinUnik = unique(binCode);
jumlahSampelBin = zeros(size(kodeBinUnik));
for k = 1:numel(kodeBinUnik)
    jumlahSampelBin(k) = sum(binCode == kodeBinUnik(k));
end
T_bin = table(kodeBinUnik, jumlahSampelBin, ...
    'VariableNames', {'KodeBin','JumlahSampel'});
fprintf('\n--- DISTRIBUSI KODE BIN (BERDASARKAN SAMPEL) ---\n');
disp(T_bin);

% Hitung perubahan kode bin nonzero sebagai kejadian pergantian kode.
idxBinChange = [true; diff(binCode) ~= 0];
binEvent = binCode(idxBinChange);
binEvent = binEvent(binEvent ~= 0);
if isempty(binEvent)
    fprintf('Tidak ditemukan kejadian kode bin nonzero.\n');
else
    fprintf('Urutan kode bin nonzero saat berubah: ');
    fprintf('%g ', binEvent);
    fprintf('\n');
end

%% 7. Analisis KPI tambahan bila tersedia
kpiCycle = [];
kpiAttempt = [];
kpiSpeed = [];

if ~isempty(sim_cycleTimeOut)
    [tCycle, kpiCycle] = dataTimeseries(sim_cycleTimeOut);
    kpiCycle = kpiCycle(:);
    kpiCycle = kpiCycle(isfinite(kpiCycle));
end
if ~isempty(sim_attemptOut)
    [~, kpiAttempt] = dataTimeseries(sim_attemptOut);
    kpiAttempt = kpiAttempt(:);
    kpiAttempt = kpiAttempt(isfinite(kpiAttempt));
end
if ~isempty(sim_speedOut)
    [~, kpiSpeed] = dataTimeseries(sim_speedOut);
    kpiSpeed = kpiSpeed(:);
    kpiSpeed = kpiSpeed(isfinite(kpiSpeed));
end

fprintf('\n--- KPI TAMBAHAN ---\n');
if ~isempty(kpiCycle)
    fprintf('Cycle time rata-rata      : %.3f s\n', mean(kpiCycle));
    fprintf('Cycle time minimum        : %.3f s\n', min(kpiCycle));
    fprintf('Cycle time maksimum       : %.3f s\n', max(kpiCycle));
else
    fprintf('Sinyal cycle time tidak tersedia.\n');
end
if ~isempty(kpiAttempt)
    fprintf('Percobaan ambil minimum   : %.0f\n', min(kpiAttempt));
    fprintf('Percobaan ambil maksimum  : %.0f\n', max(kpiAttempt));
else
    fprintf('Sinyal attempt count tidak tersedia.\n');
end
if ~isempty(kpiSpeed)
    fprintf('Kecepatan output rata-rata: %.4f m/s\n', mean(kpiSpeed));
else
    fprintf('Sinyal speed output tidak tersedia.\n');
end

%% 8. Buat folder keluaran
folderOutput = fullfile(pwd, 'hasil_analisis_simulink');
if ~exist(folderOutput, 'dir')
    mkdir(folderOutput);
end

%% 9. Grafik dashboard
fig = figure('Name','Dashboard Analisis Dobot Stateflow', ...
    'Color','w','Position',[80 60 1400 850]);

subplot(3,2,1);
stairs(t, state, 'LineWidth', 1.3);
yticks(kodeState);
yticklabels(namaState);
ylim([-0.5 5.5]);
title('Stateflow Process Status');
xlabel('Waktu (s)'); ylabel('Status');
grid on;

subplot(3,2,2);
stairs(t, conveyor, 'LineWidth', 1.3);
yticks([0 1]);
yticklabels({'Berhenti','Berjalan'});
ylim([-0.2 1.2]);
title('Kondisi Conveyor');
xlabel('Waktu (s)'); ylabel('Kondisi');
grid on;

subplot(3,2,3);
stairs(t, binCode, 'LineWidth', 1.3);
yticks(kodeBinUnik);
title('Kode Bin / Tujuan Sortir');
xlabel('Waktu (s)'); ylabel('Kode bin');
grid on;

subplot(3,2,4);
bar(categorical(namaState), durasiState);
title('Durasi pada Setiap State');
xlabel('State'); ylabel('Durasi (s)');
grid on;

subplot(3,2,5);
bar(categorical({'Berjalan','Berhenti'}), ...
    [durasiBerjalan durasiBerhenti]);
title('Durasi Operasi Conveyor');
ylabel('Durasi (s)');
grid on;

subplot(3,2,6);
if ~isempty(kpiCycle)
    plot(kpiCycle, '-o', 'LineWidth', 1.2);
    title('Cycle Time Output');
    xlabel('Sampel KPI'); ylabel('Waktu (s)');
    grid on;
else
    axis off;
    text(0.1,0.5,'Sinyal cycle time tidak tersedia','FontSize',12);
end

sgtitle('Dashboard Analisis Simulink - Dobot Sorting');

saveas(fig, fullfile(folderOutput, 'dashboard_stateflow_dobot.png'));

%% 10. Simpan tabel dan data analisis
writetable(T_state, fullfile(folderOutput, 'rekap_stateflow.csv'));
writetable(T_transisi, fullfile(folderOutput, 'urutan_transisi_state.csv'));
writetable(T_bin, fullfile(folderOutput, 'rekap_kode_bin.csv'));

ringkasan = table( ...
    numel(t), t(end)-t(1), jumlahSelesai, jumlahError, ...
    durasiBerjalan, durasiBerhenti, persenBerjalan, persenBerhenti, ...
    'VariableNames', {'JumlahSampel','DurasiSimulasiDetik', ...
    'JumlahMasukDONE','JumlahMasukERROR','DurasiConveyorBerjalan', ...
    'DurasiConveyorBerhenti','PersenConveyorBerjalan','PersenConveyorBerhenti'});
writetable(ringkasan, fullfile(folderOutput, 'ringkasan_simulasi.csv'));

save(fullfile(folderOutput, 'data_analisis_dobot.mat'), ...
    't','state','conveyor','binCode','T_state','T_transisi','T_bin','ringkasan');

fprintf('\n============================================\n');
fprintf(' ANALISIS SELESAI\n');
fprintf(' Hasil disimpan di: %s\n', folderOutput);
fprintf('============================================\n');

%% FUNGSI LOKAL
function x = ambilSinyal(nama)
    x = [];
    if evalin('base', sprintf('exist(''%s'',''var'')', nama))
        x = evalin('base', nama);
        return;
    end

    if evalin('base', 'exist(''simOut'',''var'')')
        so = evalin('base', 'simOut');
        try
            x = so.get(nama);
        catch
            x = [];
        end
    end
end

function [waktu, data] = dataTimeseries(ts)
    if isa(ts, 'timeseries')
        waktu = ts.Time;
        data = ts.Data;
    elseif isnumeric(ts)
        data = ts;
        waktu = (0:numel(data)-1)';
    else
        error('Format sinyal tidak didukung. Harus berupa timeseries atau numerik.');
    end
    waktu = double(waktu(:));
    data = double(squeeze(data));
    data = data(:);
    if numel(waktu) ~= numel(data)
        error('Panjang waktu dan data sinyal tidak sama.');
    end
end

function yq = selaraskan(tx, x, tq)
    tx = tx(:);
    x = x(:);
    tq = tq(:);
    if numel(tx) == numel(tq) && all(abs(tx-tq) < 1e-9)
        yq = x;
    else
        yq = interp1(tx, x, tq, 'nearest', 'extrap');
    end
end

function nama = namaKode(kode)
    nama = cell(numel(kode),1);
    for i = 1:numel(kode)
        switch round(kode(i))
            case 0, nama{i} = 'IDLE';
            case 1, nama{i} = 'DETECTION';
            case 2, nama{i} = 'PICK';
            case 3, nama{i} = 'PLACE';
            case 4, nama{i} = 'DONE';
            case 5, nama{i} = 'ERROR';
            otherwise, nama{i} = 'UNKNOWN';
        end
    end
end
