%% BUILD_DOBOT_SORTING_SIMULINK_R2022A_LENGKAP.m
% DOBOT SORTING SOAL 3
% Model Simulink + Stateflow untuk replay CSV dari program Python asli.
% Kompatibilitas target: MATLAB R2022a + Simulink + Stateflow.
%
% MODEL INI ADALAH OFFLINE REPLAY:
% - Membaca catatan CSV hasil program Python.
% - Memodelkan urutan IDLE -> DETECTION -> PICK -> PLACE -> DONE/ERROR.
% - Tidak mengirim perintah ke CoppeliaSim atau Dobot secara real-time.
%
% CARA:
% 1. Jalankan script ini.
% 2. Pilih CSV 12 kolom dari Python.
% 3. Script membuat file SLX, menjalankan simulasi, mengambil output,
%    dan menyimpan hasil ke folder output_simulink di sebelah CSV.

clear; clc; close all;

fprintf('\n============================================================\n');
fprintf(' DOBOT SORTING - SIMULINK + STATEFLOW | MATLAB R2022a\n');
fprintf(' CSV OFFLINE REPLAY - VERSI LENGKAP DAN DIPERBAIKI\n');
fprintf('============================================================\n');

%% 1. Validasi Simulink dan Stateflow
if isempty(ver('simulink'))
    error('Simulink tidak tersedia. Periksa instalasi/lisensi MATLAB.');
end
if exist('Stateflow.Chart','class') ~= 8
    error('Stateflow tidak tersedia. Model ini memerlukan Stateflow.');
end

%% 2. Pilih dan baca CSV
[fileName, folderName] = uigetfile({'*.csv','CSV hasil sorting (*.csv)'}, ...
    'Pilih CSV hasil sorting Dobot (12 kolom)');
if isequal(fileName,0)
    error('Pemilihan CSV dibatalkan.');
end
csvPath = fullfile(folderName,fileName);
T = readtable(csvPath,'VariableNamingRule','preserve');

required = {'Nomor','Waktu_Deteksi','Waktu_Selesai','Warna_Aktual', ...
    'Warna_Terdeteksi','Piksel','Suction_Berhasil','Sortir_Berhasil', ...
    'Percobaan_Ambil','Kecepatan_Conveyor_mps','Durasi_Siklus_s','Status'};
missing = setdiff(required,T.Properties.VariableNames);
if ~isempty(missing)
    error('Kolom CSV tidak lengkap: %s',strjoin(missing,', '));
end
N = height(T);
if N == 0
    error('CSV tidak memiliki baris data.');
end

%% 3. Konversi kolom numerik dan label
numericNames = {'Nomor','Piksel','Suction_Berhasil','Sortir_Berhasil', ...
    'Percobaan_Ambil','Kecepatan_Conveyor_mps','Durasi_Siklus_s'};
for k=1:numel(numericNames)
    nm = numericNames{k};
    if ~isnumeric(T.(nm))
        T.(nm) = str2double(string(T.(nm)));
    else
        T.(nm) = double(T.(nm));
    end
end

detected = upper(strtrim(string(T.Warna_Terdeteksi)));

% Kode warna: 0=tidak dikenal, 1=MERAH, 2=HIJAU, 3=BIRU.
colorPerObject = zeros(N,1);
colorPerObject(detected=="MERAH") = 1;
colorPerObject(detected=="HIJAU") = 2;
colorPerObject(detected=="BIRU")  = 3;

suctionPerObject = T.Suction_Berhasil;
sortPerObject = T.Sortir_Berhasil;
speedPerObject = T.Kecepatan_Conveyor_mps;
cyclePerObject = T.Durasi_Siklus_s;
attemptPerObject = T.Percobaan_Ambil;

% Sanitasi data hilang / tidak valid.
suctionPerObject(~isfinite(suctionPerObject)) = 0;
sortPerObject(~isfinite(sortPerObject)) = 0;
speedPerObject(~isfinite(speedPerObject)) = 0;
cyclePerObject(~isfinite(cyclePerObject) | cyclePerObject<=0) = 1;
attemptPerObject(~isfinite(attemptPerObject) | attemptPerObject<0) = 0;

%% 4. Susun waktu mulai setiap objek
% Utamakan timestamp deteksi. Jika timestamp gagal dibaca/tidak berurutan,
% gunakan durasi siklus + jeda 1 detik sebagai timeline simulasi.
useTimestamp = false;
try
    tDetect = datetime(string(T.Waktu_Deteksi), ...
        'InputFormat','yyyy-MM-dd HH:mm:ss');
    useTimestamp = all(~isnat(tDetect));
catch
    useTimestamp = false;
end

if useTimestamp
    objectStart = seconds(tDetect - tDetect(1));
    objectStart = objectStart(:);
    if any(diff(objectStart)<0)
        warning('Timestamp tidak berurutan. Menggunakan timeline sintetis.');
        useTimestamp = false;
    end
end

if ~useTimestamp
    objectStart = zeros(N,1);
    tCursor = 0;
    for k=1:N
        objectStart(k) = tCursor;
        tCursor = tCursor + cyclePerObject(k) + 1.0;
    end
end

%% 5. Buat event replay
% Phase code: 1=DETECTION, 2=PICK, 3=PLACE, 4=DONE.
% Waktu fase di dalam durasi siklus: 0%, 25%, 60%, 100%.
nEvents = 4*N;
eventTime = zeros(nEvents,1);
phaseCmd = zeros(nEvents,1);
eventColor = zeros(nEvents,1);
eventSuction = zeros(nEvents,1);
eventSort = zeros(nEvents,1);
eventSpeed = zeros(nEvents,1);
eventCycle = zeros(nEvents,1);
eventAttempt = zeros(nEvents,1);

idx = 0;
for k=1:N
    phaseTimes = objectStart(k) + [0; 0.25; 0.60; 1.00]*cyclePerObject(k);
    for ph=1:4
        idx = idx + 1;
        eventTime(idx) = phaseTimes(ph);
        phaseCmd(idx) = ph;
        eventColor(idx) = colorPerObject(k);
        eventSuction(idx) = suctionPerObject(k);
        eventSort(idx) = sortPerObject(k);
        eventSpeed(idx) = speedPerObject(k);
        eventCycle(idx) = cyclePerObject(k);
        eventAttempt(idx) = attemptPerObject(k);
    end
end

% Urutkan seluruh event menurut waktu.
[eventTime,order] = sort(eventTime);
phaseCmd = phaseCmd(order);
eventColor = eventColor(order);
eventSuction = eventSuction(order);
eventSort = eventSort(order);
eventSpeed = eventSpeed(order);
eventCycle = eventCycle(order);
eventAttempt = eventAttempt(order);

% Tambahkan sampel penahan pada waktu akhir simulasi. Sampel ini memastikan
% seluruh sinyal memiliki data hingga StopTime, meskipun Interpolate=off.
simulationStopTime = max(eventTime) + 0.5;
eventTime(end+1,1) = simulationStopTime;
phaseCmd(end+1,1) = phaseCmd(end);
eventColor(end+1,1) = eventColor(end);
eventSuction(end+1,1) = eventSuction(end);
eventSort(end+1,1) = eventSort(end);
eventSpeed(end+1,1) = eventSpeed(end);
eventCycle(end+1,1) = eventCycle(end);
eventAttempt(end+1,1) = eventAttempt(end);

% Buat timeseries di Base Workspace.
assignin('base','ts_phaseCmd',timeseries(phaseCmd,eventTime));
assignin('base','ts_colorCode',timeseries(eventColor,eventTime));
assignin('base','ts_suctionOK',timeseries(eventSuction,eventTime));
assignin('base','ts_sortingOK',timeseries(eventSort,eventTime));
assignin('base','ts_speedCmd',timeseries(eventSpeed,eventTime));
assignin('base','ts_cycleTime',timeseries(eventCycle,eventTime));
assignin('base','ts_attemptCount',timeseries(eventAttempt,eventTime));

%% 6. Buat model baru
model = 'Dobot_Sorting_CSV_Stateflow';

% Tutup model lama jika sedang terbuka agar tidak terjadi konflik.
if bdIsLoaded(model)
    close_system(model,0);
end
new_system(model);
open_system(model);

set_param(model, ...
    'SolverType','Fixed-step', ...
    'Solver','FixedStepDiscrete', ...
    'FixedStep','0.05', ...
    'StopTime',num2str(simulationStopTime), ...
    'SaveTime','on', ...
    'SignalLogging','on', ...
    'ReturnWorkspaceOutputs','on');

%% 7. Buat blok From Workspace dengan final-value hold
inputNames = {'phaseCmd','colorCode','suctionOK','sortingOK', ...
    'speedCmd','cycleTime','attemptCount'};
timeseriesNames = {'ts_phaseCmd','ts_colorCode','ts_suctionOK', ...
    'ts_sortingOK','ts_speedCmd','ts_cycleTime','ts_attemptCount'};
inputY = [65 125 185 245 305 365 425];

for k=1:numel(inputNames)
    blockPath = [model '/' inputNames{k}];
    add_block('simulink/Sources/From Workspace',blockPath, ...
        'VariableName',timeseriesNames{k}, ...
        'Interpolate','off', ...
        'Position',[35 inputY(k) 175 inputY(k)+32]);

    % KUNCI PERBAIKAN:
    % Pertahankan nilai terakhir setelah sampel terakhir timeseries.
    set_param(blockPath, ...
        'Interpolate','off', ...
        'OutputAfterFinalValue','Holding final value');
end

%% 8. Tambahkan Chart Stateflow
chartBlock = [model '/Sorting_Stateflow'];
add_block('sflib/Chart',chartBlock,'Position',[385 135 625 390]);

root = sfroot;
chart = root.find('-isa','Stateflow.Chart','Path',chartBlock);
if isempty(chart)
    error('Chart Stateflow gagal dibuat. Periksa instalasi Stateflow.');
end
chart.ActionLanguage = 'MATLAB';

% Input Stateflow.
chartInputs = {'phaseCmd','colorCode','suctionOK','sortingOK', ...
    'speedCmd','cycleTime','attemptCount'};
for k=1:numel(chartInputs)
    data = Stateflow.Data(chart);
    data.Name = chartInputs{k};
    data.Scope = 'Input';
    data.Port = k;
end

% Output Stateflow.
chartOutputs = {'stateCode','conveyorRun','binCode','speedOut', ...
    'cycleTimeOut','attemptOut'};
for k=1:numel(chartOutputs)
    data = Stateflow.Data(chart);
    data.Name = chartOutputs{k};
    data.Scope = 'Output';
    data.Port = k;
end

%% 9. Buat state dan label aksi
% State code: 0=IDLE, 1=DETECTION, 2=PICK, 3=PLACE, 4=DONE, 5=ERROR.
idle = Stateflow.State(chart);
idle.Name = 'IDLE';
idle.Position = [35 45 105 60];
idle.LabelString = sprintf(['IDLE\n' ...
    'during:\n stateCode=0;\n conveyorRun=1;\n binCode=0;\n' ...
    ' speedOut=speedCmd;\n cycleTimeOut=cycleTime;\n attemptOut=attemptCount;']);

detection = Stateflow.State(chart);
detection.Name = 'DETECTION';
detection.Position = [185 45 130 70];
detection.LabelString = sprintf(['DETECTION\n' ...
    'during:\n stateCode=1;\n conveyorRun=0;\n binCode=colorCode;\n' ...
    ' speedOut=speedCmd;\n cycleTimeOut=cycleTime;\n attemptOut=attemptCount;']);

pick = Stateflow.State(chart);
pick.Name = 'PICK';
pick.Position = [365 45 105 70];
pick.LabelString = sprintf(['PICK\n' ...
    'during:\n stateCode=2;\n conveyorRun=0;\n binCode=colorCode;\n' ...
    ' speedOut=speedCmd;\n cycleTimeOut=cycleTime;\n attemptOut=attemptCount;']);

place = Stateflow.State(chart);
place.Name = 'PLACE';
place.Position = [520 45 105 70];
place.LabelString = sprintf(['PLACE\n' ...
    'during:\n stateCode=3;\n conveyorRun=0;\n binCode=colorCode;\n' ...
    ' speedOut=speedCmd;\n cycleTimeOut=cycleTime;\n attemptOut=attemptCount;']);

done = Stateflow.State(chart);
done.Name = 'DONE';
done.Position = [685 45 105 70];
done.LabelString = sprintf(['DONE\n' ...
    'during:\n stateCode=4;\n conveyorRun=1;\n binCode=colorCode;\n' ...
    ' speedOut=speedCmd;\n cycleTimeOut=cycleTime;\n attemptOut=attemptCount;']);

err = Stateflow.State(chart);
err.Name = 'ERROR';
err.Position = [520 180 105 70];
err.LabelString = sprintf(['ERROR\n' ...
    'during:\n stateCode=5;\n conveyorRun=0;\n binCode=0;\n' ...
    ' speedOut=speedCmd;\n cycleTimeOut=cycleTime;\n attemptOut=attemptCount;']);

% Initial transition.
initialTransition = Stateflow.Transition(chart);
initialTransition.Destination = idle;
initialTransition.DestinationOClock = 0;
initialTransition.LabelString = '';

% Transisi berdasarkan phase dan status hasil rekaman.
makeTransition(chart,idle,detection,'[phaseCmd == 1]');
makeTransition(chart,detection,pick, ...
    '[phaseCmd == 2 && colorCode >= 1 && colorCode <= 3]');
makeTransition(chart,detection,err, ...
    '[phaseCmd == 2 && (colorCode < 1 || colorCode > 3)]');
makeTransition(chart,pick,place,'[phaseCmd == 3 && suctionOK == 1]');
makeTransition(chart,pick,err,'[phaseCmd == 3 && suctionOK ~= 1]');
makeTransition(chart,place,done,'[phaseCmd == 4 && sortingOK == 1]');
makeTransition(chart,place,err,'[phaseCmd == 4 && sortingOK ~= 1]');
makeTransition(chart,done,detection,'[phaseCmd == 1]');
makeTransition(chart,err,detection,'[phaseCmd == 1]');

%% 10. Hubungkan input ke Stateflow
for k=1:numel(inputNames)
    add_line(model,[inputNames{k} '/1'], ...
        ['Sorting_Stateflow/' num2str(k)],'autorouting','on');
end

%% 11. Tambahkan Scope
scopeStatus = [model '/Scope_Status_Conveyor'];
add_block('simulink/Sinks/Scope',scopeStatus, ...
    'NumInputPorts','4','Position',[800 125 945 250]);

scopeKPI = [model '/Scope_KPI'];
add_block('simulink/Sinks/Scope',scopeKPI, ...
    'NumInputPorts','2','Position',[800 300 945 385]);

for k=1:4
    add_line(model,['Sorting_Stateflow/' num2str(k)], ...
        ['Scope_Status_Conveyor/' num2str(k)],'autorouting','on');
end
add_line(model,'Sorting_Stateflow/5','Scope_KPI/1','autorouting','on');
add_line(model,'Sorting_Stateflow/6','Scope_KPI/2','autorouting','on');

%% 12. Tambahkan To Workspace
% Semua output dikirim ke SimulationOutput ketika sim() dijalankan.
for k=1:numel(chartOutputs)
    blockName = ['ToWs_' chartOutputs{k}];
    blockPath = [model '/' blockName];
    y = 430 + (k-1)*55;
    add_block('simulink/Sinks/To Workspace',blockPath, ...
        'VariableName',['sim_' chartOutputs{k}], ...
        'SaveFormat','Timeseries', ...
        'Position',[800 y 945 y+28]);
    add_line(model,['Sorting_Stateflow/' num2str(k)], ...
        [blockName '/1'],'autorouting','on');
end

%% 13. Simpan model SLX
set_param(model,'ZoomFactor','FitSystem');
slxPath = fullfile(folderName,[model '.slx']);
save_system(model,slxPath);
open_system(model);

fprintf('\nModel berhasil dibuat:\n%s\n',slxPath);
fprintf('Jumlah objek CSV: %d\n',N);
fprintf('Jumlah event utama: %d\n',4*N);
fprintf('Jumlah event termasuk sampel penahan: %d\n',numel(eventTime));
fprintf('Stop time simulasi: %.3f s\n',simulationStopTime);

%% 14. Jalankan simulasi otomatis dan ambil output
fprintf('\nMenjalankan simulasi offline replay...\n');
try
    simOut = sim(model,'ReturnWorkspaceOutputs','on');

    % Ambil output To Workspace dari SimulationOutput.
    outputNames = {'sim_stateCode','sim_conveyorRun','sim_binCode', ...
        'sim_speedOut','sim_cycleTimeOut','sim_attemptOut'};
    outputData = struct();

    for k=1:numel(outputNames)
        try
            outputData.(outputNames{k}) = simOut.get(outputNames{k});
        catch
            warning('Output %s tidak ditemukan pada SimulationOutput.',outputNames{k});
        end
    end

    % Salin hasil ke Base Workspace agar bisa diperiksa dengan unique().
    for k=1:numel(outputNames)
        nm=outputNames{k};
        if isfield(outputData,nm) && ~isempty(outputData.(nm))
            assignin('base',nm,outputData.(nm));
        end
    end

    % Simpan hasil simulasi.
    outputDir = fullfile(folderName,'output_simulink');
    if ~exist(outputDir,'dir'), mkdir(outputDir); end
    save(fullfile(outputDir,'hasil_simulasi_dobot_stateflow.mat'), ...
        'simOut','outputData','T','eventTime','phaseCmd');

    fprintf('\nSIMULASI BERHASIL.\n');
    fprintf('Output disimpan di:\n%s\n',outputDir);

    % Cetak nilai unik setiap output jika tersedia.
    fprintf('\nPemeriksaan nilai unik output:\n');
    for k=1:numel(outputNames)
        nm=outputNames{k};
        if isfield(outputData,nm) && isa(outputData.(nm),'timeseries')
            vals=outputData.(nm).Data;
            fprintf('%s: ',nm);
            disp(unique(vals(:))');
        end
    end
catch ME
    fprintf(2,'\nSimulasi otomatis belum berhasil.\n');
    fprintf(2,'Pesan MATLAB: %s\n',ME.message);
    fprintf(['Model SLX tetap tersimpan. Periksa Diagnostic Viewer dan ' ...
        'kirimkan pesan error lengkap untuk perbaikan berikutnya.\n']);
end

fprintf('\n============================================================\n');
fprintf('PROSES PEMBUATAN MODEL SELESAI.\n');
fprintf('Model: %s\n',slxPath);
fprintf('============================================================\n');

%% FUNGSI LOKAL
function makeTransition(chart,sourceState,destinationState,label)
    transition = Stateflow.Transition(chart);
    transition.Source = sourceState;
    transition.Destination = destinationState;
    transition.LabelString = label;
end
