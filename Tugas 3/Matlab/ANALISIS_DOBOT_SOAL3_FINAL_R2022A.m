%% ANALISIS DOBOT SORTING - SOAL 3 (FINAL, MATLAB R2022a)
% Kompatibel dengan CSV 12 kolom dari PROGRAM_DOBOT_TUGAS3_DENGAN_CSV_LENGKAP.py
% Tidak menggunakan confusionmat(), boxplot(), atau toolbox statistik.
%
% CATATAN METODOLOGI:
% 1) Warna_Aktual adalah label warna saat objek di-spawn oleh program.
% 2) Kesesuaian warna dihitung pada baris yang tercatat di CSV saja.
% 3) Sortir_Berhasil adalah status alur program, bukan verifikasi visual
%    bahwa objek benar-benar masuk ke wadah yang benar.
% 4) Kecepatan_Conveyor_mps adalah setpoint program, bukan hasil pengukuran.
% 5) CSV tidak mencatat objek yang tidak pernah terdeteksi; karena itu
%    missed-object rate tidak dapat dihitung dari file ini.
%
% CARA PAKAI:
% Jalankan script, lalu pilih file hasil_sorting_robot_*.csv.

clear; clc; close all;
fprintf('\n============================================================\n');
fprintf('  ANALISIS DOBOT SORTING ROBOT - SOAL 3 | MATLAB R2022a\n');
fprintf('============================================================\n');

%% A. PILIH DAN BACA CSV
[fileName, folderName] = uigetfile({'*.csv','CSV files (*.csv)'}, ...
    'Pilih CSV hasil sorting Dobot');
if isequal(fileName,0)
    error('Pemilihan CSV dibatalkan oleh pengguna.');
end
csvPath = fullfile(folderName,fileName);
fprintf('File CSV: %s\n',csvPath);

try
    T = readtable(csvPath,'VariableNamingRule','preserve');
catch ME
    error('Gagal membaca CSV. Periksa format file.\nDetail: %s',ME.message);
end
if height(T)==0
    error('CSV terbaca tetapi tidak memiliki baris data.');
end

required = {'Nomor','Waktu_Deteksi','Waktu_Selesai','Warna_Aktual', ...
    'Warna_Terdeteksi','Piksel','Suction_Berhasil','Sortir_Berhasil', ...
    'Percobaan_Ambil','Kecepatan_Conveyor_mps','Durasi_Siklus_s','Status'};
missing = setdiff(required,T.Properties.VariableNames);
if ~isempty(missing)
    error('Kolom berikut tidak ditemukan: %s',strjoin(missing,', '));
end

%% B. NORMALISASI TIPE DATA
numericNames = {'Nomor','Piksel','Suction_Berhasil','Sortir_Berhasil', ...
    'Percobaan_Ambil','Kecepatan_Conveyor_mps','Durasi_Siklus_s'};
for k=1:numel(numericNames)
    nm=numericNames{k};
    if ~isnumeric(T.(nm))
        T.(nm)=str2double(string(T.(nm)));
    else
        T.(nm)=double(T.(nm));
    end
end

actual = upper(strtrim(string(T.Warna_Aktual)));
detected = upper(strtrim(string(T.Warna_Terdeteksi)));
status = upper(strtrim(string(T.Status)));
classes = ["MERAH","HIJAU","BIRU"];
N = height(T);

% Waktu: format utama yyyy-MM-dd HH:mm:ss, fallback menggunakan datetime.
try
    tDetect = datetime(string(T.Waktu_Deteksi), ...
        'InputFormat','yyyy-MM-dd HH:mm:ss');
catch
    tDetect = NaT(N,1);
end
try
    tFinish = datetime(string(T.Waktu_Selesai), ...
        'InputFormat','yyyy-MM-dd HH:mm:ss');
catch
    tFinish = NaT(N,1);
end

%% C. VALIDASI DAN KPI DASAR
validDuration = isfinite(T.Durasi_Siklus_s) & T.Durasi_Siklus_s>=0;
validPixels = isfinite(T.Piksel) & T.Piksel>=0;
validAttempts = isfinite(T.Percobaan_Ambil) & T.Percobaan_Ambil>=0;
validSpeed = isfinite(T.Kecepatan_Conveyor_mps);
validSuction = isfinite(T.Suction_Berhasil);
validSort = isfinite(T.Sortir_Berhasil);

nSuction = sum(T.Suction_Berhasil(validSuction)==1);
nSort = sum(T.Sortir_Berhasil(validSort)==1);
nSuccess = sum(status=="SUCCESS");
nSuctionDen = sum(validSuction);
nSortDen = sum(validSort);

if nSuctionDen>0, suctionRate=100*nSuction/nSuctionDen; else, suctionRate=NaN; end
if nSortDen>0, sortRate=100*nSort/nSortDen; else, sortRate=NaN; end
statusRate=100*nSuccess/N;

cycle = T.Durasi_Siklus_s(validDuration);
if isempty(cycle)
    meanCycle=NaN; medianCycle=NaN; stdCycle=NaN;
    minCycle=NaN; maxCycle=NaN; totalCycle=NaN;
else
    meanCycle=mean(cycle);
    medianCycle=median(cycle);
    if numel(cycle)>1, stdCycle=std(cycle); else, stdCycle=0; end
    minCycle=min(cycle); maxCycle=max(cycle); totalCycle=sum(cycle);
end

if any(validSpeed)
    meanSpeed=mean(T.Kecepatan_Conveyor_mps(validSpeed));
    minSpeed=min(T.Kecepatan_Conveyor_mps(validSpeed));
    maxSpeed=max(T.Kecepatan_Conveyor_mps(validSpeed));
else
    meanSpeed=NaN; minSpeed=NaN; maxSpeed=NaN;
end

%% D. CONFUSION MATRIX MANUAL (TANPA TOOLBOX)
validColor = ismember(actual,classes) & ismember(detected,classes);
a = actual(validColor);
d = detected(validColor);
C = zeros(3,3);  % baris=aktual, kolom=terdeteksi
for i=1:numel(a)
    rr=find(classes==a(i),1);
    cc=find(classes==d(i),1);
    if ~isempty(rr) && ~isempty(cc)
        C(rr,cc)=C(rr,cc)+1;
    end
end
nCompared=sum(C(:));
if nCompared>0
    colorAgreement=100*sum(diag(C))/nCompared;
    precision=diag(C)./max(sum(C,1)',1);
    recall=diag(C)./max(sum(C,2),1);
    f1=2*(precision.*recall)./max(precision+recall,eps);
else
    colorAgreement=NaN;
    precision=nan(3,1); recall=nan(3,1); f1=nan(3,1);
end

%% E. RINGKASAN WARNA, STATUS, DAN KECEPATAN
actualCount=zeros(3,1);
detectedCount=zeros(3,1);
meanPixelByColor=nan(3,1);
meanDurationByColor=nan(3,1);
for k=1:3
    actualCount(k)=sum(actual==classes(k));
    detectedCount(k)=sum(detected==classes(k));
    ix=(detected==classes(k));
    px=T.Piksel(ix & validPixels);
    du=T.Durasi_Siklus_s(ix & validDuration);
    if ~isempty(px), meanPixelByColor(k)=mean(px); end
    if ~isempty(du), meanDurationByColor(k)=mean(du); end
end

ColorSummary=table(classes',actualCount,detectedCount,meanPixelByColor, ...
    meanDurationByColor,'VariableNames',{'Warna','JumlahWarnaAktual', ...
    'JumlahTerdeteksi','RataRataPiksel','RataRataDurasi_s'});
ColorMetrics=table(classes',diag(C),sum(C,2),precision*100, ...
    recall*100,f1*100,'VariableNames',{'Warna','PrediksiBenar', ...
    'JumlahAktualTercatat','Precision_pct','Recall_pct','F1_pct'});

statusNames=unique(status);
statusCounts=zeros(numel(statusNames),1);
for k=1:numel(statusNames)
    statusCounts(k)=sum(status==statusNames(k));
end
StatusSummary=table(statusNames,statusCounts, ...
    'VariableNames',{'Status','JumlahRecord'});

% Kecepatan per objek; tidak menganggap setpoint sebagai pengukuran aktual.
speedValues=unique(T.Kecepatan_Conveyor_mps(validSpeed));
speedCounts=zeros(numel(speedValues),1);
for k=1:numel(speedValues)
    speedCounts(k)=sum(T.Kecepatan_Conveyor_mps==speedValues(k));
end
SpeedSummary=table(speedValues,speedCounts, ...
    'VariableNames',{'KecepatanSetpoint_mps','JumlahRecord'});

%% F. ANALISIS JEDA ANTARDETEKSI
% Ini adalah selang waktu timestamp deteksi berturut-turut, bukan durasi
% pemrosesan robot. Hanya dihitung bila timestamp berhasil dibaca.
interDetection = nan(N,1);
if all(~isnat(tDetect))
    [sortedTime,orderTime]=sort(tDetect);
    gaps=seconds(diff(sortedTime));
    for k=2:N
        interDetection(orderTime(k))=gaps(k-1);
    end
end
validGap=isfinite(interDetection) & interDetection>=0;
if any(validGap), meanGap=mean(interDetection(validGap)); else, meanGap=NaN; end

%% G. CETAK RINGKASAN DI COMMAND WINDOW
fprintf('\n-------------------- KPI UTAMA --------------------\n');
fprintf('Jumlah objek tercatat                  : %d\n',N);
fprintf('Status SUCCESS                         : %d/%d (%.2f%%)\n',nSuccess,N,statusRate);
fprintf('Suction berhasil                       : %d/%d (%.2f%%)\n',nSuction,nSuctionDen,suctionRate);
fprintf('Sortir program berhasil                : %d/%d (%.2f%%)\n',nSort,nSortDen,sortRate);
fprintf('Kesesuaian label warna                 : %.2f%% (%d objek dibandingkan)\n',colorAgreement,nCompared);
fprintf('Rata-rata durasi siklus                : %.4f s\n',meanCycle);
fprintf('Median durasi siklus                   : %.4f s\n',medianCycle);
fprintf('Standar deviasi durasi                 : %.4f s\n',stdCycle);
fprintf('Durasi tercepat / terlama              : %.4f / %.4f s\n',minCycle,maxCycle);
fprintf('Total akumulasi durasi siklus          : %.4f s\n',totalCycle);
fprintf('Rata-rata setpoint conveyor             : %.4f m/s\n',meanSpeed);
fprintf('Rata-rata jeda antar timestamp deteksi : %.4f s\n',meanGap);
fprintf('\n---------------- RINGKASAN WARNA ------------------\n');
disp(ColorSummary);
fprintf('---------------- METRIK PER KELAS -----------------\n');
disp(ColorMetrics);
fprintf('---------------- RINGKASAN STATUS -----------------\n');
disp(StatusSummary);
fprintf('------------- DISTRIBUSI SETPOINT -----------------\n');
disp(SpeedSummary);

%% H. DASHBOARD PROFESIONAL 3 x 3
fig=figure('Name','Dashboard Final - Dobot Sorting Soal 3', ...
    'Color','w','Units','normalized','Position',[0.025 0.04 0.95 0.90]);
tl=tiledlayout(fig,3,3,'TileSpacing','compact','Padding','compact');
title(tl,'DASHBOARD ANALISIS DOBOT SORTING ROBOT | SOAL 3', ...
    'FontSize',16,'FontWeight','bold');

% 1. Distribusi warna aktual vs terdeteksi
ax=nexttile(tl,1);
bar(ax,[actualCount detectedCount],'grouped');
set(ax,'XTick',1:3,'XTickLabel',cellstr(classes));
ylabel(ax,'Jumlah objek'); title(ax,'Distribusi Warna');
legend(ax,{'Warna aktual','Warna terdeteksi'},'Location','best');
grid(ax,'on');

% 2. Confusion matrix
ax=nexttile(tl,2);
imagesc(ax,C); axis(ax,'equal'); axis(ax,'tight'); colorbar(ax);
set(ax,'XTick',1:3,'XTickLabel',cellstr(classes), ...
    'YTick',1:3,'YTickLabel',cellstr(classes));
xlabel(ax,'Warna terdeteksi'); ylabel(ax,'Warna aktual');
title(ax,sprintf('Confusion Matrix | %.1f%%',colorAgreement));
for r=1:3
    for c=1:3
        text(ax,c,r,sprintf('%d',C(r,c)),'HorizontalAlignment','center', ...
            'VerticalAlignment','middle','FontWeight','bold','Color','k');
    end
end

% 3. Status proses (jumlah record per status)
ax=nexttile(tl,3);
bar(ax,statusCounts);
set(ax,'XTick',1:numel(statusNames),'XTickLabel',cellstr(statusNames));
xtickangle(ax,20);
ylabel(ax,'Jumlah record'); title(ax,'Distribusi Status Proses');
grid(ax,'on');

% 4. Durasi siklus setiap objek + garis rata-rata
ax=nexttile(tl,4);
plot(ax,T.Nomor(validDuration),T.Durasi_Siklus_s(validDuration), ...
    '-o','LineWidth',1.5,'MarkerSize',5); hold(ax,'on');
if isfinite(meanCycle)
    yline(ax,meanCycle,'--','Rata-rata','LineWidth',1.2);
end
xlabel(ax,'Nomor objek'); ylabel(ax,'Durasi siklus (s)');
title(ax,'Durasi Siklus per Objek'); grid(ax,'on');

% 5. Rata-rata durasi per warna
ax=nexttile(tl,5);
bar(ax,meanDurationByColor);
set(ax,'XTick',1:3,'XTickLabel',cellstr(classes));
ylabel(ax,'Rata-rata durasi (s)');
title(ax,'Durasi Rata-rata Berdasarkan Warna'); grid(ax,'on');

% 6. Piksel mask per objek
ax=nexttile(tl,6);
bar(ax,T.Nomor(validPixels),T.Piksel(validPixels));
xlabel(ax,'Nomor objek'); ylabel(ax,'Jumlah piksel');
title(ax,'Jumlah Piksel Mask per Objek'); grid(ax,'on');

% 7. Percobaan pengambilan per objek
ax=nexttile(tl,7);
bar(ax,T.Nomor(validAttempts),T.Percobaan_Ambil(validAttempts));
xlabel(ax,'Nomor objek'); ylabel(ax,'Jumlah percobaan');
title(ax,'Percobaan Pengambilan per Objek'); grid(ax,'on');

% 8. Histogram durasi siklus
ax=nexttile(tl,8);
if ~isempty(cycle)
    histogram(ax,cycle);
    xlabel(ax,'Durasi siklus (s)'); ylabel(ax,'Frekuensi');
    title(ax,'Distribusi Durasi Siklus');
else
    axis(ax,'off'); text(ax,.5,.5,'Durasi tidak tersedia','HorizontalAlignment','center');
end
grid(ax,'on');

% 9. Setpoint conveyor per objek, bukan grafik korelasi
ax=nexttile(tl,9);
if any(validSpeed)
    plot(ax,T.Nomor(validSpeed),T.Kecepatan_Conveyor_mps(validSpeed), ...
        '-s','LineWidth',1.4,'MarkerSize',5);
    xlabel(ax,'Nomor objek'); ylabel(ax,'Setpoint (m/s)');
    title(ax,'Setpoint Kecepatan Conveyor per Objek');
    grid(ax,'on');
    if minSpeed==maxSpeed
        text(ax,.04,.90,sprintf('Setpoint konstan: %.3f m/s',meanSpeed), ...
            'Units','normalized','FontWeight','bold');
    end
else
    axis(ax,'off'); text(ax,.5,.5,'Data kecepatan tidak tersedia','HorizontalAlignment','center');
end

%% I. SIMPAN OUTPUT ANALISIS
outputDir=fullfile(folderName,'output_analisis');
if ~exist(outputDir,'dir'), mkdir(outputDir); end
[~,baseName]=fileparts(fileName);

KPI=table(N,nSuccess,statusRate,nSuction,nSuctionDen,suctionRate, ...
    nSort,nSortDen,sortRate,nCompared,colorAgreement,meanCycle, ...
    medianCycle,stdCycle,minCycle,maxCycle,totalCycle,meanSpeed, ...
    minSpeed,maxSpeed,meanGap, ...
    'VariableNames',{'JumlahRecord','StatusSuccess','StatusSuccess_pct', ...
    'SuctionBerhasil','SuctionDenominator','SuctionBerhasil_pct', ...
    'SortirProgramBerhasil','SortirDenominator','SortirProgramBerhasil_pct', ...
    'ObjekDibandingkanWarna','KesesuaianWarna_pct','MeanDurasi_s', ...
    'MedianDurasi_s','StdDurasi_s','MinDurasi_s','MaxDurasi_s', ...
    'TotalDurasiAktif_s','MeanSetpoint_mps','MinSetpoint_mps', ...
    'MaxSetpoint_mps','MeanJedaDeteksi_s'});

writetable(KPI,fullfile(outputDir,[baseName '_KPI_utama.csv']));
writetable(ColorSummary,fullfile(outputDir,[baseName '_ringkasan_warna.csv']));
writetable(ColorMetrics,fullfile(outputDir,[baseName '_metrik_warna.csv']));
writetable(StatusSummary,fullfile(outputDir,[baseName '_ringkasan_status.csv']));
writetable(SpeedSummary,fullfile(outputDir,[baseName '_distribusi_setpoint.csv']));
writematrix(C,fullfile(outputDir,[baseName '_confusion_matrix.csv']));

% Ekspor dashboard PNG dan FIG
try
    exportgraphics(fig,fullfile(outputDir,[baseName '_dashboard_final.png']), ...
        'Resolution',300);
catch
    saveas(fig,fullfile(outputDir,[baseName '_dashboard_final.png']));
end
savefig(fig,fullfile(outputDir,[baseName '_dashboard_final.fig']));

% Simpan data analisis untuk pemeriksaan ulang
save(fullfile(outputDir,[baseName '_hasil_analisis.mat']), ...
    'T','C','KPI','ColorSummary','ColorMetrics','StatusSummary', ...
    'SpeedSummary','interDetection','colorAgreement');

fprintf('\n============================================================\n');
fprintf('SELESAI. Semua output tersimpan di:\n%s\n',outputDir);
fprintf('============================================================\n');

%% J. BATASAN INTERPRETASI UNTUK LAPORAN
fprintf('\nBATASAN INTERPRETASI:\n');
fprintf(['- Persentase kesesuaian warna hanya berdasarkan record yang masuk CSV.\n' ...
    '- Warna_Aktual adalah label spawning program, bukan ground truth independen.\n' ...
    '- Sortir_Berhasil menunjukkan alur program selesai, bukan bukti visual lokasi objek.\n' ...
    '- Kecepatan conveyor adalah setpoint 0.05 m/s (jika demikian di CSV), bukan pengukuran aktual.\n' ...
    '- Missed-object rate tidak dapat dihitung tanpa log semua objek yang di-spawn.\n' ...
    '- Grafik kecepatan tidak mengklaim hubungan sebab-akibat dengan durasi.\n']);
