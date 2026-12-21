%% DOBOT SOAL 1 - FK, IK GEOMETRIK, MOVEL CARTESIAN, VALIDASI
% MATLAB R2022a - tanpa Robotics Toolbox.
%
% Model acuan: Dobot Magician 3-DOF dengan base yaw + dua sendi planar.
% Parameter geometri yang dipakai dari model Dobot Magician yang
% dipublikasikan: L2=135 mm, L3=147 mm, L4=59.7 mm, L1=0 mm.
%
% PENTING:
% - Ini model geometri acuan literatur, bukan otomatis identik dengan
%   frame/zero-offset scene CoppeliaSim milik Anda.
% - Cocokkan FK dengan suctionCup world position pada beberapa pose.
% - Joint4/tool rotation tidak memengaruhi posisi XYZ pada model ini.
% - Jangan klaim error <=1 mm sebelum hasil validasi CoppeliaSim tersedia.

clear; clc; close all;

%% 1. PARAMETER MODEL (meter, derajat untuk batas)
L1 = 0.000;
L2 = 0.135;
L3 = 0.147;
L4 = 0.0597;

% Batas awal sesuai konfigurasi scene/proyek yang pernah diekstrak.
% Pastikan kembali dari joint interval aktual CoppeliaSim.
qMin = [-90, 0, -10];
qMax = [180, 85, 85];

fprintf('Dobot Magician geometric model\n');
fprintf('L1=%.4f, L2=%.4f, L3=%.4f, L4=%.4f m\n',L1,L2,L3,L4);

%% 2. FK DARI COMMAND JOINT [q1 q2 q3] DALAM DERAJAT
% Rumus posisi:
% rho = L2*sin(q2) + L3*cos(q3) + L4
% z   = L1 + L2*cos(q2) - L3*sin(q3)
% x=rho*cos(q1), y=rho*sin(q1)

jointTestDeg = [ ...
    0   20   0;
    50  20   0;
    50  45  62;
    60  60  40;
    80  50  50;
    10  60 -10];

Ptest = zeros(size(jointTestDeg,1),3);
for k=1:size(jointTestDeg,1)
    Ptest(k,:) = dobotFK(jointTestDeg(k,:),L1,L2,L3,L4);
end

disp('=== FK: JOINT KE CARTESIAN ===');
disp(array2table([jointTestDeg Ptest], ...
    'VariableNames',{'q1_deg','q2_deg','q3_deg','X_m','Y_m','Z_m'}));

%% 3. IK GEOMETRIK DAN UJI ROUND-TRIP FK(IK(P))
% IK mengembalikan kandidat cabang elbow-up/down dan memilih solusi
% yang memenuhi batas joint serta paling dekat dengan konfigurasi acuan.
roundTripError_mm = zeros(size(Ptest,1),1);
IKresult = nan(size(jointTestDeg));

for k=1:size(Ptest,1)
    [qSol,ok] = dobotIK(Ptest(k,:),jointTestDeg(k,:), ...
        L1,L2,L3,L4,qMin,qMax);
    if ~ok
        error('IK gagal pada titik uji %d. Periksa batas/frame/geometri.',k);
    end
    IKresult(k,:) = qSol;
    Pback = dobotFK(qSol,L1,L2,L3,L4);
    roundTripError_mm(k) = 1000*norm(Pback-Ptest(k,:));
end

disp('=== IK DAN VALIDASI ROUND-TRIP ===');
disp(array2table([jointTestDeg IKresult roundTripError_mm], ...
    'VariableNames',{'q1_in','q2_in','q3_in', ...
    'q1_IK','q2_IK','q3_IK','roundTrip_mm'}));

fprintf('Maksimum error numerik FK(IK(P)): %.9f mm\n', ...
    max(roundTripError_mm));

%% 4. GENERASI MOVEL CARTESIAN DENGAN PROFIL QUINTIC
% Contoh: gerak lurus dari APPROACH ke PICK untuk tiap cuboid.
% Endpoint diambil dari FK command joint Python, lalu interpolasi garis
% lurus Cartesian dan IK dihitung pada setiap sampel.

APPROACH = [50 20 0; 60 60 0; 80 40 0];
PICK     = [50 45 62; 60 60 40; 80 50 50];

Tmove = 2.0;       % detik per lintasan Cartesian
dt = 0.01;
n = round(Tmove/dt);
t = (0:n)'*dt;
tau = t/Tmove;
s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;

allMoveL = cell(3,1);
allMoveLJoint = cell(3,1);
allMoveLTime = cell(3,1);

for c=1:3
    p0 = dobotFK(APPROACH(c,:),L1,L2,L3,L4);
    p1 = dobotFK(PICK(c,:),L1,L2,L3,L4);

    Pline = p0 + s.*(p1-p0);
    Qline = zeros(numel(t),3);
    qPrev = APPROACH(c,:);

    for k=1:numel(t)
        [qNow,ok] = dobotIK(Pline(k,:),qPrev,L1,L2,L3,L4,qMin,qMax);
        if ~ok
            error(['MoveL cuboid %d tidak dapat diselesaikan pada sampel %d. ' ...
                   'Titik mungkin di luar workspace atau batas joint.'],c,k);
        end
        Qline(k,:) = qNow;
        qPrev = qNow;
    end

    % Verifikasi bahwa FK dari hasil IK mengikuti garis Cartesian.
    Pcheck = zeros(size(Pline));
    for k=1:numel(t)
        Pcheck(k,:) = dobotFK(Qline(k,:),L1,L2,L3,L4);
    end
    e_mm = 1000*sqrt(sum((Pcheck-Pline).^2,2));
    fprintf('MoveL cuboid %d: max FK-IK numerical deviation = %.6f mm\n', ...
        c,max(e_mm));

    allMoveL{c}=Pline;
    allMoveLJoint{c}=Qline;
    allMoveLTime{c}=t;

    Tout = table(t,Pline(:,1),Pline(:,2),Pline(:,3), ...
        Qline(:,1),Qline(:,2),Qline(:,3),e_mm, ...
        'VariableNames',{'time_s','X_m','Y_m','Z_m', ...
        'q1_deg','q2_deg','q3_deg','FK_IK_error_mm'});
    writetable(Tout,sprintf('MoveL_Cuboid_%d.csv',c));
end

%% 5. PLOT LINTASAN CARTESIAN
figure('Color','w','Name','Dobot MoveL Cartesian');
hold on; grid on; axis equal;
for c=1:3
    P=allMoveL{c};
    plot3(P(:,1),P(:,2),P(:,3),'LineWidth',1.5);
    plot3(P(1,1),P(1,2),P(1,3),'o','MarkerFaceColor','g');
    plot3(P(end,1),P(end,2),P(end,3),'o','MarkerFaceColor','r');
end
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('MoveL Cartesian: Garis Lurus Approach ke Pick');
legend('Cuboid 1','Start 1','End 1', ...
       'Cuboid 2','Start 2','End 2', ...
       'Cuboid 3','Start 3','End 3','Location','best');
saveas(gcf,'Dobot_MoveL_Cartesian.png');

%% 6. EKSPOR RINGKASAN VALIDASI MODEL
validation = table((1:size(Ptest,1))',roundTripError_mm, ...
    'VariableNames',{'TestPoint','FK_IK_RoundTripError_mm'});
writetable(validation,'FK_IK_RoundTrip_Validation.csv');

fprintf('\nSelesai membuat FK, IK, dan contoh MoveL Cartesian.\n');
fprintf(['PERINGATAN: round-trip numerik hanya memeriksa konsistensi ' ...
    'persamaan model. Ini BELUM membuktikan akurasi terhadap CoppeliaSim.\n']);

%% LOCAL FUNCTIONS
function p = dobotFK(qDeg,L1,L2,L3,L4)
    q1=deg2rad(qDeg(1));
    q2=deg2rad(qDeg(2));
    q3=deg2rad(qDeg(3));
    rho=L2*sin(q2)+L3*cos(q3)+L4;
    z=L1+L2*cos(q2)-L3*sin(q3);
    p=[rho*cos(q1),rho*sin(q1),z];
end

function [qBest,ok] = dobotIK(p,qSeed,L1,L2,L3,L4,qMin,qMax)
    x=p(1); y=p(2); z=p(3);
    rho=hypot(x,y);
    xp=rho-L4;
    zp=z-L1;

    c=(xp^2+zp^2-L2^2-L3^2)/(2*L2*L3);
    if c < -1-1e-10 || c > 1+1e-10
        qBest=[NaN NaN NaN]; ok=false; return;
    end
    c=max(-1,min(1,c));
    deltaAbs=acos(c);
    q1=atan2d(y,x);
    candidates=zeros(2,3);

    deltaList=[deltaAbs,-deltaAbs];
    for ii=1:2
        delta=deltaList(ii);
        q2=atan2(xp,zp)-atan2(L3*sin(delta),L2+L3*cos(delta));
        beta=q2+delta;
        q3=beta-pi/2;
        candidates(ii,:)=[q1,rad2deg(q2),rad2deg(q3)];
    end

    valid=false(2,1);
    score=inf(2,1);
    for ii=1:2
        q=candidates(ii,:);
        valid(ii)=all(q>=qMin-1e-8) && all(q<=qMax+1e-8);
        if valid(ii)
            score(ii)=norm(q-qSeed);
        end
    end
    if ~any(valid)
        qBest=[NaN NaN NaN]; ok=false; return;
    end
    score(~valid)=inf;
    [~,idx]=min(score);
    qBest=candidates(idx,:);
    ok=true;
end
