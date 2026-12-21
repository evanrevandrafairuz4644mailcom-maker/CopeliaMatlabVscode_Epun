%% BUILD_SIMULINK_DOBOT_SOAL1_LENGKAP_R2022A.m
% Model Simulink Soal 1: Dobot Pick-and-Place
% Isi: quintic joint trajectory, servo sendi orde-2, q/dq/ddq,
%      dashboard, metrik tracking, pemeriksaan batas, dan ekspor CSV.
% FK/IK dan MoveL tidak dibuat-buat: perlu model frame/linkage yang tervalidasi.
%
% MATLAB R2022a. Simulink diperlukan. Tidak memakai Robotics Toolbox.
%
% PENTING:
% - Waypoint berasal dari perintah joint dalam tugas1_keseluruhan(2).py.
% - Durasi segmen dan parameter servo di bawah adalah asumsi simulasi,
%   bukan hasil pengukuran motor. Kalibrasikan dari trace CoppeliaSim.
% - FK menggunakan geometri link yang diekstrak dari scene bila tersedia.
%   Verifikasi frame/sumbu dan bandingkan terhadap suctionCup di CoppeliaSim
%   sebelum mengklaim akurasi FK <= 1 mm.
% - CSV 93 siklus hanya berisi ringkasan waktu/status, bukan trace joint.
%   Karena itu CSV siklus tidak bisa menghasilkan q(t) aktual.

clear; clc; close all;

%% A. KONFIGURASI
MODEL = 'Dobot_Soal1_Trajectory_Servo_FINAL_R2022A';
OUTDIR = fullfile(pwd,'hasil_simulink_soal1');
if ~exist(OUTDIR,'dir'), mkdir(OUTDIR); end

% Joint command dari tugas1_keseluruhan(2).py, diasumsikan derajat.
HOME = [0 0 0 0];
APPROACH = [50 20 0 0; 60 60 0 0; 80 40 0 0];
PICK = [50 45 62 0; 60 60 40 0; 80 50 50 0];
CONVEYOR_APPROACH = [10 50 -20 0];
CONVEYOR_POSITION = [10 60 -10 0];

% Urutan satu batch untuk tiga cuboid berdasarkan urutan Python.
% Ini adalah referensi joint-space MoveJ. Gerak garis lurus Cartesian
% MoveL belum dapat diklaim sebelum IK geometrik Dobot divalidasi.
WAYPOINT_DEG = [HOME];
for k = 1:3
    WAYPOINT_DEG = [WAYPOINT_DEG; ...
        APPROACH(k,:); ...
        PICK(k,:); ...
        APPROACH(k,:); ...
        CONVEYOR_APPROACH; ...
        CONVEYOR_POSITION; ...
        CONVEYOR_APPROACH; ...
        HOME]; %#ok<AGROW>
end

SEGMENT_TIME = 2.0;     % percobaan tuning lebih lambat, detik per segmen
DT = 0.01;              % sample time
ZETA = 0.90;            % asumsi redaman servo
WN = [12 12 12 12];     % asumsi frekuensi natural rad/s per joint
MAX_VEL_DEG = [90 90 90 90]; % batas referensi ilustratif, deg/s
MAX_ACC_DEG = [180 180 180 180]; % deg/s^2

% Geometri FK:
% Prioritas membaca transformasi_fk.json hasil ekstraksi scene.
% Jika file tidak ada, FK tidak dibuat dan script tetap membuat servo/
% trajectory. Jangan isi dimensi robot dengan tebakan untuk laporan.
GEOM_JSON = fullfile(pwd,'transformasi_fk.json');

%% B. GENERASI TRAJEKTORI QUINTIC (ruang sendi)
qWay = deg2rad(WAYPOINT_DEG);
% Gunakan indeks integer agar tidak muncul timestamp hampir-duplikat
% akibat pembulatan floating-point pada ujung waktu simulasi.
totalTime = (size(qWay,1)-1)*SEGMENT_TIME;
nSteps = round(totalTime/DT);
if abs(nSteps*DT-totalTime) > 1e-10
    error('Total waktu harus merupakan kelipatan DT. Sesuaikan SEGMENT_TIME atau DT.');
end
t = (0:nSteps)' * DT;
qRef = zeros(numel(t),4);
dqRef = zeros(numel(t),4);
ddqRef = zeros(numel(t),4);

for seg = 1:size(qWay,1)-1
    t0 = (seg-1)*SEGMENT_TIME;
    idx = t >= t0 & t <= t0+SEGMENT_TIME;
    tau = (t(idx)-t0)/SEGMENT_TIME;
    s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
    ds = (30*tau.^2 - 60*tau.^3 + 30*tau.^4)/SEGMENT_TIME;
    dds = (60*tau - 180*tau.^2 + 120*tau.^3)/(SEGMENT_TIME^2);
    delta = qWay(seg+1,:) - qWay(seg,:);
    qRef(idx,:) = qWay(seg,:) + s.*delta;
    dqRef(idx,:) = ds.*delta;
    ddqRef(idx,:) = dds.*delta;
end
% pastikan titik terakhir tepat
qRef(end,:) = qWay(end,:);

% Batas kinematik referensi (peringatan, tidak memotong trajectory)
maxVelObserved = max(abs(rad2deg(dqRef)),[],1);
maxAccObserved = max(abs(rad2deg(ddqRef)),[],1);
fprintf('\nPuncak kecepatan referensi (deg/s): '); fprintf('%.2f ',maxVelObserved); fprintf('\n');
fprintf('Puncak percepatan referensi (deg/s^2): '); fprintf('%.2f ',maxAccObserved); fprintf('\n');
if any(maxVelObserved > MAX_VEL_DEG)
    warning('Ada kecepatan referensi melebihi batas ilustratif MAX_VEL_DEG.');
end
if any(maxAccObserved > MAX_ACC_DEG)
    warning('Ada percepatan referensi melebihi batas ilustratif MAX_ACC_DEG.');
end

% timeseries input per joint (rad)
for j=1:4
    assignin('base',sprintf('qref_ts%d',j),timeseries(qRef(:,j),t));
end

%% C. BANGUN MODEL SIMULINK
if bdIsLoaded(MODEL), close_system(MODEL,0); end
new_system(MODEL);
open_system(MODEL);
% Fixed-step ode4 menghindari sampel akhir yang sangat berdekatan
% seperti yang pernah memicu lonjakan numerik pada blok Derivative.
set_param(MODEL, ...
    'StopTime', sprintf('%.15g',t(end)), ...
    'SolverType','Fixed-step', ...
    'Solver','ode4', ...
    'FixedStep',sprintf('%.15g',DT));

% Layout per joint: From Workspace -> Transfer Fcn -> q output
for j=1:4
    y = 60 + (j-1)*145;
    src = sprintf('%s/q_ref_J%d',MODEL,j);
    tfb = sprintf('%s/Servo_J%d',MODEL,j);
    d1 = sprintf('%s/Velocity_J%d',MODEL,j);
    d2 = sprintf('%s/Acceleration_J%d',MODEL,j);
    add_block('simulink/Sources/From Workspace',src, ...
        'VariableName',sprintf('qref_ts%d',j), ...
        'Interpolate','on','Position',[35 y 145 y+35]);
    add_block('simulink/Continuous/Transfer Fcn',tfb, ...
        'Numerator',sprintf('[%.12g]',WN(j)^2), ...
        'Denominator',sprintf('[1 %.12g %.12g]',2*ZETA*WN(j),WN(j)^2), ...
        'Position',[220 y 345 y+35]);
    add_block('simulink/Continuous/Derivative',d1, ...
        'Position',[420 y 520 y+35]);
    add_block('simulink/Continuous/Derivative',d2, ...
        'Position',[595 y 695 y+35]);
    add_line(MODEL,sprintf('q_ref_J%d/1',j),sprintf('Servo_J%d/1',j),'autorouting','on');
    add_line(MODEL,sprintf('Servo_J%d/1',j),sprintf('Velocity_J%d/1',j),'autorouting','on');
    add_line(MODEL,sprintf('Velocity_J%d/1',j),sprintf('Acceleration_J%d/1',j),'autorouting','on');
end

% Mux q, dq, ddq ke Scope dan To Workspace
for group=1:3
    if group==1, nm='qAct'; suffix='Servo_J'; x=345; y=700;
    elseif group==2, nm='dqAct'; suffix='Velocity_J'; x=520; y=700;
    else, nm='ddqAct'; suffix='Acceleration_J'; x=695; y=700; end
    muxPath=[MODEL '/Mux_' nm];
    add_block('simulink/Signal Routing/Mux',muxPath, ...
        'Inputs','4','Position',[x y x+25 y+100]);
end

% Bangun Mux dengan koneksi dari masing-masing cabang
for j=1:4
    add_line(MODEL,sprintf('Servo_J%d/1',j),sprintf('Mux_qAct/%d',j),'autorouting','on');
    add_line(MODEL,sprintf('Velocity_J%d/1',j),sprintf('Mux_dqAct/%d',j),'autorouting','on');
    add_line(MODEL,sprintf('Acceleration_J%d/1',j),sprintf('Mux_ddqAct/%d',j),'autorouting','on');
end

add_block('simulink/Sinks/Scope',[MODEL '/Scope_Posisi_Joint'], ...
    'Position',[850 60 1040 170]);
add_block('simulink/Sinks/Scope',[MODEL '/Scope_Kecepatan_Joint'], ...
    'Position',[850 220 1040 330]);
add_block('simulink/Sinks/Scope',[MODEL '/Scope_Percepatan_Joint'], ...
    'Position',[850 380 1040 490]);
add_line(MODEL,'Mux_qAct/1','Scope_Posisi_Joint/1','autorouting','on');
add_line(MODEL,'Mux_dqAct/1','Scope_Kecepatan_Joint/1','autorouting','on');
add_line(MODEL,'Mux_ddqAct/1','Scope_Percepatan_Joint/1','autorouting','on');

add_block('simulink/Sinks/To Workspace',[MODEL '/ToWorkspace_q'], ...
    'VariableName','sim_qAct','SaveFormat','Timeseries','Position',[1080 60 1215 90]);
add_block('simulink/Sinks/To Workspace',[MODEL '/ToWorkspace_dq'], ...
    'VariableName','sim_dqAct','SaveFormat','Timeseries','Position',[1080 220 1215 250]);
add_block('simulink/Sinks/To Workspace',[MODEL '/ToWorkspace_ddq'], ...
    'VariableName','sim_ddqAct','SaveFormat','Timeseries','Position',[1080 380 1215 410]);
add_line(MODEL,'Mux_qAct/1','ToWorkspace_q/1','autorouting','on');
add_line(MODEL,'Mux_dqAct/1','ToWorkspace_dq/1','autorouting','on');
add_line(MODEL,'Mux_ddqAct/1','ToWorkspace_ddq/1','autorouting','on');

save_system(MODEL,fullfile(pwd,[MODEL '.slx']));
fprintf('\nModel Simulink dibuat: %s.slx\n',MODEL);

%% D. JALANKAN SIMULASI
simOut = sim(MODEL,'ReturnWorkspaceOutputs','on');
sim_qAct = simOut.get('sim_qAct');
sim_dqAct = simOut.get('sim_dqAct');
sim_ddqAct = simOut.get('sim_ddqAct');
assignin('base','sim_qAct',sim_qAct);
assignin('base','sim_dqAct',sim_dqAct);
assignin('base','sim_ddqAct',sim_ddqAct);

%% E. DASHBOARD TRAJEKTORI DAN SERVO
[tq,Q] = tsdata(sim_qAct);
[~,DQ] = tsdata(sim_dqAct);
[~,DDQ] = tsdata(sim_ddqAct);

fig=figure('Name','Soal 1 - Trajectory and Servo Analysis','Color','w', ...
    'Position',[60 50 1450 900]);
subplot(3,2,1);
plot(t,rad2deg(qRef),'LineWidth',1.15); hold on;
plot(tq,rad2deg(Q),'--','LineWidth',1.0);
title('Posisi Joint: Referensi vs Respons Servo');
xlabel('Waktu (s)'); ylabel('Sudut (deg)'); grid on;
legend('q1 ref','q2 ref','q3 ref','q4 ref','q1 act','q2 act','q3 act','q4 act','Location','eastoutside');

subplot(3,2,2);
plot(tq,rad2deg(DQ),'LineWidth',1.1);
title('Kecepatan Joint'); xlabel('Waktu (s)'); ylabel('deg/s'); grid on;
legend('J1','J2','J3','J4');

subplot(3,2,3);
plot(tq,rad2deg(DDQ),'LineWidth',1.1);
title('Percepatan Joint'); xlabel('Waktu (s)'); ylabel('deg/s^2'); grid on;
legend('J1','J2','J3','J4');

subplot(3,2,4);
plot(t,rad2deg(dqRef),'LineWidth',1.1);
title('Kecepatan Trajektori Quintic'); xlabel('Waktu (s)'); ylabel('deg/s'); grid on;

subplot(3,2,5);
plot(t,rad2deg(ddqRef),'LineWidth',1.1);
title('Percepatan Trajektori Quintic'); xlabel('Waktu (s)'); ylabel('deg/s^2'); grid on;

subplot(3,2,6);
err = rad2deg(qRef - interp1(tq,Q,t,'linear','extrap'));
plot(t,err,'LineWidth',1.0);
title('Galat Pelacakan Joint'); xlabel('Waktu (s)'); ylabel('Error (deg)'); grid on;
legend('J1','J2','J3','J4');


saveas(fig,fullfile(OUTDIR,'dashboard_trajectory_servo.png'));

%% E2. METRIK TRACKING SERVO DAN PEMERIKSAAN BATAS
% Q, DQ, DDQ dan qRef/dqRef/ddqRef semuanya dalam radian/rad-based units.
QrefOnSimTime = interp1(t,qRef,tq,'linear','extrap');
DQrefOnSimTime = interp1(t,dqRef,tq,'linear','extrap');
errRad = QrefOnSimTime - Q;
errDeg = rad2deg(errRad);
rmseDeg = sqrt(mean(errDeg.^2,1));
maxErrDeg = max(abs(errDeg),[],1);
maxVelActDeg = max(abs(rad2deg(DQ)),[],1);
maxAccActDeg = max(abs(rad2deg(DDQ)),[],1);

jointMetric = table((1:4)',rmseDeg(:),maxErrDeg(:), ...
    maxVelActDeg(:),maxAccActDeg(:), ...
    'VariableNames',{'Joint','RMSE_deg','MaxAbsError_deg', ...
    'MaxAbsVelocity_deg_s','MaxAbsAcceleration_deg_s2'});
writetable(jointMetric,fullfile(OUTDIR,'metrik_tracking_servo.csv'));
disp('=== METRIK TRACKING SERVO ===');
disp(jointMetric);

% Batas di bawah adalah parameter pemeriksaan awal yang sebelumnya
% dipakai dalam script, bukan spesifikasi pabrikan yang telah diverifikasi.
velocityLimitCheck = MAX_VEL_DEG;
accelerationLimitCheck = MAX_ACC_DEG;
velViolation = maxVelActDeg > velocityLimitCheck;
accViolation = maxAccActDeg > accelerationLimitCheck;
if any(velViolation)
    warning('Respons servo melampaui batas kecepatan pemeriksaan ilustratif.');
end
if any(accViolation)
    warning('Respons servo melampaui batas percepatan pemeriksaan ilustratif.');
end

%% E3. OPSI PERBANDINGAN DENGAN TRACE JOINT COPPELIASIM
% Format CSV yang diterima:
% time_s,motor1_deg,motor2_deg,motor3_deg,motor4_deg
% File log Python lama hanya menyimpan batch/cycle/status/duration,
% sehingga tidak cukup untuk membandingkan respons joint terhadap waktu.
traceFile = fullfile(pwd,'coppeliasim_joint_trace.csv');
if isfile(traceFile)
    try
        Ttrace = readtable(traceFile);
        requiredCols = {'time_s','motor1_deg','motor2_deg','motor3_deg','motor4_deg'};
        if all(ismember(requiredCols,Ttrace.Properties.VariableNames))
            tc = Ttrace.time_s(:);
            qcDeg = [Ttrace.motor1_deg,Ttrace.motor2_deg, ...
                     Ttrace.motor3_deg,Ttrace.motor4_deg];
            [tc,ia] = unique(tc,'stable');
            qcDeg = qcDeg(ia,:);
            qSimAtTcDeg = rad2deg(interp1(tq,Q,tc,'linear','extrap'));
            compareErr = qcDeg - qSimAtTcDeg;
            compareRMSE = sqrt(mean(compareErr.^2,1));
            compareMax = max(abs(compareErr),[],1);
            compareTable = table((1:4)',compareRMSE(:),compareMax(:), ...
                'VariableNames',{'Joint','RMSE_CoppeliaSim_vs_Simulink_deg', ...
                'MaxAbsError_deg'});
            writetable(compareTable,fullfile(OUTDIR,'perbandingan_coppeliasim_simulink.csv'));
            disp('=== PERBANDINGAN COPPELIASIM VS SIMULINK ===');
            disp(compareTable);
            fcmp=figure('Name','CoppeliaSim vs Simulink','Color','w');
            for jj=1:4
                subplot(2,2,jj);
                plot(tc,qcDeg(:,jj),'k','LineWidth',1.1); hold on;
                plot(tc,qSimAtTcDeg(:,jj),'r--','LineWidth',1.1);
                grid on; xlabel('Waktu (s)'); ylabel('Sudut (deg)');
                title(sprintf('Joint %d',jj));
                legend('CoppeliaSim','Simulink','Location','best');
            end
            saveas(fcmp,fullfile(OUTDIR,'perbandingan_coppeliasim_simulink.png'));
        else
            warning(['CSV trace ditemukan tetapi nama kolom tidak sesuai. ' ...
                'Diperlukan time_s,motor1_deg,...,motor4_deg.']);
        end
    catch ME
        warning('Gagal membaca trace CoppeliaSim: %s',ME.message);
    end
else
    fprintf(['\nTRACE JOINT COPPELIASIM BELUM ADA. Perbandingan respons aktual ' ...
        'belum dapat dihitung dari CSV siklus lama karena CSV tersebut hanya ' ...
        'berisi status dan durasi per siklus.\n']);
end

%% E4. RINGKASAN KPI CSV SIKLUS (JIKA FILE DIPILIH)
% Menghitung completion rate dan waktu siklus dari log lama.
% Status SUCCESS pada program Python saat ini menandakan urutan program
% selesai tanpa exception, bukan verifikasi visual/sensor bahwa balok sukses.
try
    [logName,logPath] = uigetfile('*.csv', ...
        'Pilih CSV log siklus Python (Cancel untuk melewati)');
    if ~isequal(logName,0)
        Tlog = readtable(fullfile(logPath,logName));
        if all(ismember({'status','duration_sec'},Tlog.Properties.VariableNames))
            statusText = upper(string(Tlog.status));
            nAttempt = height(Tlog);
            nSuccess = sum(statusText=="SUCCESS");
            nFailed = sum(statusText=="FAILED");
            completionRate = 100*nSuccess/max(nAttempt,1);
            durations = Tlog.duration_sec(statusText=="SUCCESS");
            if isempty(durations), meanCycle=NaN; medianCycle=NaN;
            else, meanCycle=mean(durations,'omitnan'); medianCycle=median(durations,'omitnan'); end
            cycleKPI = table(nAttempt,nSuccess,nFailed,completionRate, ...
                meanCycle,medianCycle, ...
                'VariableNames',{'Attempts','ProgramSuccess','Failed', ...
                'ProgramCompletion_pct','MeanCycle_sec','MedianCycle_sec'});
            writetable(cycleKPI,fullfile(OUTDIR,'kpi_log_python.csv'));
            disp('=== KPI LOG PYTHON (PROGRAM-LEVEL) ===');
            disp(cycleKPI);
            if completionRate < 95
                warning('Program-level completion rate belum mencapai 95%%.');
            end
            fprintf(['Catatan: completion rate ini bukan keberhasilan fisik terverifikasi. ' ...
                'Butuh sensor/posisi objek untuk memvalidasi pemindahan balok.\n']);
        else
            warning('CSV yang dipilih tidak memiliki kolom status dan duration_sec.');
        end
    end
catch ME
    warning('Analisis KPI CSV dilewati: %s',ME.message);
end


%% F. STATUS FK/IK DAN MOVEL
% PENTING:
% File transformasi_fk.json yang tersedia hanya berisi satu pose.
% Jarak motor1..motor4 pada satu pose tidak cukup untuk menurunkan FK/IK
% mekanisme Dobot yang memiliki linkage. Karena itu program ini TIDAK
% menghasilkan lintasan FK planar yang berpotensi menyesatkan.
%
% Untuk menyelesaikan FK/IK dan MoveL secara sah diperlukan:
% 1) hierarchy/parent-child lengkap dan transformasi joint frame;
% 2) sumbu rotasi setiap joint pada frame yang konsisten;
% 3) minimal beberapa pose joint berbeda beserta posisi/orientasi suctionCup;
% 4) validasi FK(IK(x)) dan perbandingan terhadap CoppeliaSim.
%
% Bagian ini sengaja menandai FK/IK dan MoveL sebagai BELUM TERVERIFIKASI.
fkik_status = "BELUM TERVERIFIKASI - perlu multi-pose dan frame linkage";
movel_status = "BELUM DIIMPLEMENTASIKAN - perlu IK Cartesian tervalidasi";
fprintf('\nSTATUS KINEMATIKA:\n');
fprintf('FK/IK : %s\n',fkik_status);
fprintf('MoveL : %s\n',movel_status);

%% G. EKSPOR HASIL SIMULASI
writematrix([t rad2deg(qRef)],fullfile(OUTDIR,'referensi_joint_deg.csv'));
writematrix([tq rad2deg(Q)],fullfile(OUTDIR,'respons_posisi_joint_deg.csv'));
writematrix([tq rad2deg(DQ)],fullfile(OUTDIR,'kecepatan_joint_deg_s.csv'));
writematrix([tq rad2deg(DDQ)],fullfile(OUTDIR,'percepatan_joint_deg_s2.csv'));

% Simpan metrik tracking terbaru (menggunakan interpolasi ke waktu output).
QrefOnSimTime = interp1(t,qRef,tq,'linear','extrap');
errDegFinal = rad2deg(QrefOnSimTime-Q);
rmseDegFinal = sqrt(mean(errDegFinal.^2,1));
maxErrDegFinal = max(abs(errDegFinal),[],1);
maxVelDegFinal = max(abs(rad2deg(DQ)),[],1);
maxAccDegFinal = max(abs(rad2deg(DDQ)),[],1);

metricFinal = table((1:4)',rmseDegFinal(:),maxErrDegFinal(:), ...
    maxVelDegFinal(:),maxAccDegFinal(:), ...
    'VariableNames',{'Joint','RMSE_deg','MaxAbsError_deg', ...
    'MaxAbsVelocity_deg_s','MaxAbsAcceleration_deg_s2'});
writetable(metricFinal,fullfile(OUTDIR,'metrik_tracking_servo_final.csv'));

% Trace berwaktu untuk dibandingkan dengan CoppeliaSim jika kelak
% dibuat logger joint dengan timestamp dan satuan derajat.
traceSimulink = array2table([tq rad2deg(Q)], ...
    'VariableNames',{'time_s','motor1_deg','motor2_deg','motor3_deg','motor4_deg'});
writetable(traceSimulink,fullfile(OUTDIR,'simulink_joint_trace.csv'));

save(fullfile(OUTDIR,'hasil_simulink_soal1.mat'), ...
    't','qRef','dqRef','ddqRef','tq','Q','DQ','DDQ','WN','ZETA', ...
    'SEGMENT_TIME','WAYPOINT_DEG','errDegFinal','rmseDegFinal', ...
    'maxErrDegFinal','maxVelDegFinal','maxAccDegFinal','metricFinal');

fprintf('\n==============================================\n');
fprintf('SIMULASI SOAL 1 SELESAI\n');
fprintf('Model : %s.slx\n',MODEL);
fprintf('Hasil : %s\n',OUTDIR);
fprintf('Solver: fixed-step ode4 | FixedStep: %.4f s\n',DT);
fprintf('Metrik tracking, grafik dan ekspor data tersimpan.\n');
fprintf('Durasi total trajektori: %.2f s | Durasi tiap segmen: %.2f s\n',t(end),SEGMENT_TIME);
disp(metricFinal);
fprintf(['Catatan: FK yang dibuat masih aproksimasi; IK geometrik, MoveL ' ...
         'dan validasi galat FK <= 1 mm belum dinyatakan lulus.\n']);
fprintf('==============================================\n');

function [time,data] = tsdata(ts)
    time = ts.Time(:);
    data = squeeze(ts.Data);
    if isvector(data), data=data(:); end
end
