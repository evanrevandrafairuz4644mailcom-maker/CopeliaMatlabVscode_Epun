%% ANALISIS_SOAL1_DOBOT_DASHBOARD.m
% Dashboard analisis eksperimen Dobot Pick-and-Place.
% Mencari CSV otomatis di folder logs pada folder script, Current Folder,
% atau folder induk dari kedua lokasi tersebut.
%
% Output:
% 1) Satu dashboard Figure berisi 5 grafik + KPI.
% 2) Figure tabel ringkasan batch dan cuboid.
% 3) CSV ringkasan, PNG dashboard, dan FIG yang dapat dibuka kembali.
%
% Kolom minimal CSV:
% batch, cycle, cuboid, status, duration_sec

clear; clc; close all;

fprintf('====================================================\n');
fprintf('       DASHBOARD ANALISIS SOAL 1 - DOBOT\n');
fprintf('====================================================\n');

%% 1. Temukan folder logs secara otomatis
scriptPath = mfilename('fullpath');
if isempty(scriptPath)
    scriptFolder = pwd;
else
    scriptFolder = fileparts(scriptPath);
end

startFolders = {scriptFolder, pwd};
searchFolders = {};

% Cari folder logs pada setiap tingkat folder induk
for s = 1:numel(startFolders)
    currentFolder = startFolders{s};
    while ischar(currentFolder) && ~isempty(currentFolder)
        candidate = fullfile(currentFolder, 'logs');
        if exist(candidate, 'dir')
            searchFolders{end+1,1} = candidate; %#ok<SAGROW>
        end

        parentFolder = fileparts(currentFolder);
        if isempty(parentFolder) || strcmp(parentFolder, currentFolder)
            break;
        end
        currentFolder = parentFolder;
    end
end

% Tambahkan lokasi logs yang umum dipakai bila folder tersebut ada
commonLogs = fullfile(getenv('USERPROFILE'), ...
    'OneDrive', 'Documents', 'VSCODE', 'logs');
if exist(commonLogs, 'dir')
    searchFolders{end+1,1} = commonLogs;
end

if isempty(searchFolders)
    error(['Folder logs tidak ditemukan. Pastikan folder logs berada ' ...
        'di folder script, Current Folder, atau salah satu folder induknya.']);
end

searchFolders = unique(searchFolders, 'stable');

%% 2. Kumpulkan CSV yang sesuai
csvFiles = [];
patterns = {'soal1_30_spawning_fast_*.csv', ...
            'soal1_30_spawning_*.csv', ...
            'soal1_30_siklus_*.csv'};

for f = 1:numel(searchFolders)
    for p = 1:numel(patterns)
        found = dir(fullfile(searchFolders{f}, patterns{p}));
        for j = 1:numel(found)
            found(j).folder = searchFolders{f};
            csvFiles = [csvFiles; found(j)]; %#ok<AGROW>
        end
    end
end

if isempty(csvFiles)
    fprintf('\nFolder logs yang sudah diperiksa:\n');
    for k = 1:numel(searchFolders)
        fprintf(' - %s\n', searchFolders{k});
    end
    error(['Tidak ada CSV yang cocok. Pastikan nama file diawali ' ...
        'soal1_30_spawning_fast_, soal1_30_spawning_, atau soal1_30_siklus_.']);
end

% Hapus duplikat path
allPaths = strings(numel(csvFiles),1);
for k = 1:numel(csvFiles)
    allPaths(k) = string(fullfile(csvFiles(k).folder, csvFiles(k).name));
end
[~, uniqueIdx] = unique(allPaths, 'stable');
csvFiles = csvFiles(uniqueIdx);

%% 3. Pilih CSV dengan jumlah baris terbanyak; jika seri pilih terbaru
rowCounts = -ones(numel(csvFiles),1);
validFile = false(numel(csvFiles),1);

for k = 1:numel(csvFiles)
    thisPath = fullfile(csvFiles(k).folder, csvFiles(k).name);
    try
        tempT = readtable(thisPath, 'VariableNamingRule', 'preserve');
        rowCounts(k) = height(tempT);
        validFile(k) = true;
    catch
        warning('CSV tidak dapat dibaca dan dilewati: %s', thisPath);
    end
end

if ~any(validFile)
    error('CSV ditemukan, tetapi tidak ada yang berhasil dibaca MATLAB.');
end

candidateIdx = find(validFile);
sortMatrix = [-rowCounts(candidateIdx), -[csvFiles(candidateIdx).datenum]'];
[~, sortedIdx] = sortrows(sortMatrix, [1 2]);
selectedIdx = candidateIdx(sortedIdx(1));

filename = csvFiles(selectedIdx).name;
pathname = csvFiles(selectedIdx).folder;
csvPath = fullfile(pathname, filename);
T = readtable(csvPath, 'VariableNamingRule', 'preserve');

fprintf('\nCSV TERPILIH OTOMATIS:\n%s\n', csvPath);
fprintf('Jumlah baris: %d\n', height(T));

%% 4. Validasi dan siapkan data
requiredVars = {'batch','cycle','cuboid','status','duration_sec'};
missingVars = setdiff(requiredVars, T.Properties.VariableNames);
if ~isempty(missingVars)
    error('Kolom CSV tidak lengkap. Kolom hilang: %s', ...
        strjoin(missingVars, ', '));
end

numericVars = {'batch','cycle','cuboid','duration_sec'};
for k = 1:numel(numericVars)
    v = numericVars{k};
    if ~isnumeric(T.(v))
        T.(v) = str2double(string(T.(v)));
    else
        T.(v) = double(T.(v));
    end
end

statusText = upper(strtrim(string(T.status)));
isSuccess = statusText == "SUCCESS";
isFailed = statusText == "FAILED";
isInterrupted = statusText == "INTERRUPTED";
isOtherStatus = ~(isSuccess | isFailed | isInterrupted);

validTime = isfinite(T.duration_sec) & T.duration_sec >= 0;
validSuccessTime = isSuccess & validTime;

nRows = height(T);
nSuccess = sum(isSuccess);
nFailed = sum(isFailed);
nInterrupted = sum(isInterrupted);
nOther = sum(isOtherStatus);
nValidTime = sum(validTime);

successRate = 100*nSuccess/max(nRows,1);
failureRate = 100*nFailed/max(nRows,1);

allTimes = T.duration_sec(validTime);
successTimes = T.duration_sec(validSuccessTime);
if isempty(allTimes)
    error('Kolom duration_sec tidak memiliki data waktu yang valid.');
end

meanAll = mean(allTimes);
medianAll = median(allTimes);
stdAll = std(allTimes);
minAll = min(allTimes);
maxAll = max(allTimes);

if isempty(successTimes)
    meanSuccess = NaN;
    medianSuccess = NaN;
    stdSuccess = NaN;
else
    meanSuccess = mean(successTimes);
    medianSuccess = median(successTimes);
    if numel(successTimes) > 1
        stdSuccess = std(successTimes);
    else
        stdSuccess = 0;
    end
end

%% 5. Deteksi outlier IQR (tidak menghapus data)
outlierMask = false(nRows,1);
upperFence = NaN;
nOutlier = 0;
if numel(successTimes) >= 4
    q1 = prctile(successTimes,25);
    q3 = prctile(successTimes,75);
    upperFence = q3 + 1.5*(q3-q1);
    outlierMask = validSuccessTime & T.duration_sec > upperFence;
    nOutlier = sum(outlierMask);
end

%% 6. Ringkasan per batch
batchIDs = unique(T.batch(isfinite(T.batch)));
nB = numel(batchIDs);
batchCount = zeros(nB,1);
batchSuccess = zeros(nB,1);
batchFailed = zeros(nB,1);
batchMean = nan(nB,1);
batchMedian = nan(nB,1);
batchStd = nan(nB,1);

for i = 1:nB
    ix = T.batch == batchIDs(i);
    batchCount(i) = sum(ix);
    batchSuccess(i) = sum(isSuccess(ix));
    batchFailed(i) = sum(isFailed(ix));
    vals = T.duration_sec(ix & validSuccessTime);
    if ~isempty(vals)
        batchMean(i) = mean(vals);
        batchMedian(i) = median(vals);
        if numel(vals) > 1
            batchStd(i) = std(vals);
        else
            batchStd(i) = 0;
        end
    end
end

BatchSummary = table(batchIDs,batchCount,batchSuccess,batchFailed, ...
    batchMean,batchMedian,batchStd, ...
    'VariableNames',{'Batch','JumlahData','Berhasil','Gagal', ...
    'MeanWaktu_s','MedianWaktu_s','StdWaktu_s'});

%% 7. Ringkasan per cuboid
cuboidIDs = unique(T.cuboid(isfinite(T.cuboid)));
nC = numel(cuboidIDs);
cuboidCount = zeros(nC,1);
cuboidMean = nan(nC,1);
cuboidMedian = nan(nC,1);
cuboidStd = nan(nC,1);

for i = 1:nC
    ix = T.cuboid == cuboidIDs(i) & validSuccessTime;
    vals = T.duration_sec(ix);
    cuboidCount(i) = numel(vals);
    if ~isempty(vals)
        cuboidMean(i) = mean(vals);
        cuboidMedian(i) = median(vals);
        if numel(vals) > 1
            cuboidStd(i) = std(vals);
        else
            cuboidStd(i) = 0;
        end
    end
end

CuboidSummary = table(cuboidIDs,cuboidCount,cuboidMean, ...
    cuboidMedian,cuboidStd, ...
    'VariableNames',{'Cuboid','JumlahData','MeanWaktu_s', ...
    'MedianWaktu_s','StdWaktu_s'});

%% 8. Dashboard: satu Figure dengan 5 grafik + ringkasan KPI
dashboard = figure('Name','Dashboard Analisis Dobot Soal 1', ...
    'Color','w','Units','normalized','Position',[0.04 0.06 0.92 0.86]);

tl = tiledlayout(dashboard,3,2,'TileSpacing','compact','Padding','compact');
title(tl,'DASHBOARD ANALISIS DOBOT PICK-AND-PLACE', ...
    'FontSize',16,'FontWeight','bold');

% Grafik 1: durasi setiap siklus
ax1 = nexttile(tl,1);
plot(ax1,T.cycle(validTime),T.duration_sec(validTime),'-o', ...
    'LineWidth',1.1,'MarkerSize',3);
hold(ax1,'on');
if nOutlier > 0
    plot(ax1,T.cycle(outlierMask),T.duration_sec(outlierMask),'ro', ...
        'MarkerSize',8,'LineWidth',1.6);
    legend(ax1,{'Durasi','Kandidat outlier'},'Location','best');
end
grid(ax1,'on'); xlabel(ax1,'Nomor siklus'); ylabel(ax1,'Durasi (s)');
title(ax1,'1. Durasi Setiap Siklus');

% Grafik 2: status pengujian
ax2 = nexttile(tl,2);
bar(ax2,[nSuccess nFailed nInterrupted nOther]);
set(ax2,'XTick',1:4,'XTickLabel',{'SUCCESS','FAILED','INTERRUPTED','LAINNYA'});
ylabel(ax2,'Jumlah baris'); grid(ax2,'on');
title(ax2,sprintf('2. Status Pengujian (SUCCESS %.1f%%)',successRate));

% Grafik 3: rata-rata durasi per batch
ax3 = nexttile(tl,3);
plot(ax3,batchIDs,batchMean,'-s','LineWidth',1.2,'MarkerSize',4);
grid(ax3,'on'); xlabel(ax3,'Batch'); ylabel(ax3,'Rata-rata durasi (s)');
title(ax3,'3. Rata-rata Durasi per Batch');

% Grafik 4: rata-rata durasi per cuboid
ax4 = nexttile(tl,4);
bar(ax4,cuboidIDs,cuboidMean);
grid(ax4,'on'); xlabel(ax4,'Cuboid'); ylabel(ax4,'Rata-rata durasi (s)');
title(ax4,'4. Perbandingan Durasi per Cuboid');

% Grafik 5: distribusi durasi SUCCESS
ax5 = nexttile(tl,5);
if ~isempty(successTimes)
    histogram(ax5,successTimes);
else
    text(ax5,0.5,0.5,'Tidak ada data SUCCESS valid', ...
        'HorizontalAlignment','center');
end
grid(ax5,'on'); xlabel(ax5,'Durasi (s)'); ylabel(ax5,'Frekuensi');
title(ax5,'5. Distribusi Durasi SUCCESS');

% Tile 6: KPI / ringkasan singkat
ax6 = nexttile(tl,6);
axis(ax6,'off');
if nOutlier > 0
    outlierLines = strings(nOutlier,1);
    outlierRows = find(outlierMask);
    for k = 1:nOutlier
        r = outlierRows(k);
        outlierLines(k) = sprintf('Cycle %g | Batch %g | %.2f s', ...
            T.cycle(r),T.batch(r),T.duration_sec(r));
    end
    outlierText = strjoin(outlierLines,newline);
else
    outlierText = 'Tidak ada kandidat outlier IQR.';
end

kpiText = sprintf(['RINGKASAN HASIL\n\n' ...
    'Total data tercatat : %d\n' ...
    'SUCCESS             : %d\n' ...
    'FAILED              : %d\n' ...
    'INTERRUPTED         : %d\n' ...
    'Persentase SUCCESS  : %.2f%%\n\n' ...
    'Rata-rata durasi    : %.3f s\n' ...
    'Median durasi       : %.3f s\n' ...
    'Standar deviasi     : %.3f s\n' ...
    'Minimum             : %.3f s\n' ...
    'Maksimum            : %.3f s\n\n' ...
    'KANDIDAT OUTLIER IQR\n%s'], ...
    nRows,nSuccess,nFailed,nInterrupted,successRate, ...
    meanSuccess,medianSuccess,stdSuccess,minAll,maxAll,outlierText);
text(ax6,0.02,0.98,kpiText,'Units','normalized', ...
    'VerticalAlignment','top','FontSize',9,'Interpreter','none');
title(ax6,'6. KPI dan Catatan');

%% 9. Figure tabel ringkasan batch dan cuboid
tableFig = figure('Name','Tabel Ringkasan Dobot', ...
    'Color','w','Units','normalized','Position',[0.12 0.12 0.76 0.72]);

uitable(tableFig,'Data',table2cell(BatchSummary), ...
    'ColumnName',BatchSummary.Properties.VariableNames, ...
    'Units','normalized','Position',[0.04 0.55 0.92 0.40]);

uitable(tableFig,'Data',table2cell(CuboidSummary), ...
    'ColumnName',CuboidSummary.Properties.VariableNames, ...
    'Units','normalized','Position',[0.04 0.08 0.92 0.35]);

annotation(tableFig,'textbox',[0.04 0.94 0.92 0.05], ...
    'String','RINGKASAN PER BATCH DAN PER CUBOID', ...
    'EdgeColor','none','FontWeight','bold','FontSize',13, ...
    'HorizontalAlignment','center');

%% 10. Simpan seluruh keluaran
outputDir = fullfile(pathname,'output_analisis');
if ~exist(outputDir,'dir')
    mkdir(outputDir);
end

[~,baseName,~] = fileparts(filename);

writetable(BatchSummary,fullfile(outputDir,[baseName '_ringkasan_batch.csv']));
writetable(CuboidSummary,fullfile(outputDir,[baseName '_ringkasan_cuboid.csv']));

Overall = table(nRows,nSuccess,nFailed,nInterrupted,nOther, ...
    successRate,failureRate,nValidTime,meanAll,medianAll,stdAll, ...
    minAll,maxAll,meanSuccess,medianSuccess,stdSuccess,upperFence,nOutlier, ...
    'VariableNames',{'JumlahData','Berhasil','Gagal','Interrupted', ...
    'StatusLain','PersentaseSuccess_pct','PersentaseFailed_pct', ...
    'JumlahDurasiValid','MeanSemua_s','MedianSemua_s','StdSemua_s', ...
    'Min_s','Max_s','MeanSuccess_s','MedianSuccess_s','StdSuccess_s', ...
    'BatasOutlierIQR_s','JumlahOutlier'});
writetable(Overall,fullfile(outputDir,[baseName '_hasil_utama.csv']));

saveas(dashboard,fullfile(outputDir,[baseName '_DASHBOARD.png']));
savefig(dashboard,fullfile(outputDir,[baseName '_DASHBOARD.fig']));
saveas(tableFig,fullfile(outputDir,[baseName '_TABEL_RINGKASAN.png']));
savefig(tableFig,fullfile(outputDir,[baseName '_TABEL_RINGKASAN.fig']));

% Simpan daftar baris kandidat outlier bila ada
if nOutlier > 0
    outlierVars = intersect({'batch','cycle','cuboid','duration_sec','status'}, ...
        T.Properties.VariableNames,'stable');
    writetable(T(outlierMask,outlierVars), ...
        fullfile(outputDir,[baseName '_kandidat_outlier.csv']));
end

%% 11. Tampilkan hasil akhir di Command Window
fprintf('\n================ HASIL AKHIR ================\n');
fprintf('CSV dianalisis       : %s\n',filename);
fprintf('Jumlah data          : %d\n',nRows);
fprintf('SUCCESS              : %d\n',nSuccess);
fprintf('FAILED               : %d\n',nFailed);
fprintf('Persentase SUCCESS   : %.2f%%\n',successRate);
fprintf('Rata-rata SUCCESS    : %.4f detik\n',meanSuccess);
fprintf('Median SUCCESS       : %.4f detik\n',medianSuccess);
fprintf('Standar deviasi      : %.4f detik\n',stdSuccess);
fprintf('Kandidat outlier     : %d\n',nOutlier);
fprintf('\nHasil disimpan di:\n%s\n',outputDir);

fprintf('\nCATATAN METODOLOGI:\n');
fprintf(['SUCCESS menunjukkan urutan perintah selesai tanpa error/timeout; ' ...
    'status ini bukan verifikasi fisik keberhasilan grasp/place.\n']);
fprintf(['CSV tidak memuat posisi target dan aktual joint, sehingga tracking error ' ...
    'dan placement error belum dapat dihitung.\n']);
fprintf(['Outlier IQR tetap dipertahankan dalam statistik utama. Periksa kondisi ' ...
    'siklus outlier sebelum menarik kesimpulan performa.\n']);
fprintf(['Jika CSV berasal dari pengujian yang berbeda, jangan digabung tanpa ' ...
    'memeriksa duplikasi dan kesetaraan prosedur eksperimen.\n']);
