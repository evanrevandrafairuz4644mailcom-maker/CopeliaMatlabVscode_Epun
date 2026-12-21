%% MEMBANGUN MODEL SIMULINK KINEMATIKA MECANUM KUKA youBot
% Model menerima perintah body velocity [vf; vl; wz], menghitung 4 kecepatan
% roda, lalu mengintegrasikan pose robot pada model kinematika planar.
% Ini model plant/kontrol kinematik, bukan koneksi langsung ke CoppeliaSim.
clear; clc;

mdl = 'YouBot_Mecanum_Kinematics';
if bdIsLoaded(mdl), close_system(mdl,0); end
if exist([mdl '.slx'],'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);

% Parameter yang terukur/dikonfigurasi dari log Python.
wheelRadius = 0.05011;   % hasil kalibrasi CSV (m)
lxPlusLy = 0.38654;      % hasil pengukuran scene (m)
assignin('base','youBot_r',wheelRadius);
assignin('base','youBot_L',lxPlusLy);

% Gunakan MATLAB Function block untuk transformasi inverse/forward mecanum.
lib = 'simulink/User-Defined Functions/MATLAB Function';
add_block(lib,[mdl '/Mecanum inverse kinematics'], ...
    'Position',[230 70 440 180]);
code1 = sprintf([ ...
'function [wfl,wrl,wrr,wfr] = fcn(vf,vl,wz)\\n' ...
'%% Inverse mecanum; urutan FL, RL, RR, FR\\n' ...
'r = %.8f; L = %.8f;\\n' ...
'wfl = -(vf-vl-L*wz)/r;\\n' ...
'wrl = -(vf+vl-L*wz)/r;\\n' ...
'wrr = -(vf-vl+L*wz)/r;\\n' ...
'wfr = -(vf+vl+L*wz)/r;\\n' ...
'end'],wheelRadius,lxPlusLy);
set_param([mdl '/Mecanum inverse kinematics'],'Script',code1);

add_block('simulink/Sources/Step',[mdl '/Command vf'], ...
    'Time','1','Before','0','After','0.10','Position',[30 60 90 90]);
add_block('simulink/Sources/Step',[mdl '/Command vl'], ...
    'Time','4','Before','0','After','0.08','Position',[30 115 90 145]);
add_block('simulink/Sources/Step',[mdl '/Command wz'], ...
    'Time','7','Before','0','After','0.25','Position',[30 170 90 200]);

add_line(mdl,'Command vf/1','Mecanum inverse kinematics/1');
add_line(mdl,'Command vl/1','Mecanum inverse kinematics/2');
add_line(mdl,'Command wz/1','Mecanum inverse kinematics/3');

% Model body velocity: command ideal untuk uji respons kinematik.
% Integrator pose menggunakan transformasi body-to-world.
add_block(lib,[mdl '/Pose kinematics'], ...
    'Position',[500 80 720 190]);
code2 = sprintf([ ...
'function [xdot,ydot,psidot] = fcn(vf,vl,wz,psi)\\n' ...
'xdot = vf*cos(psi)-vl*sin(psi);\\n' ...
'ydot = vf*sin(psi)+vl*cos(psi);\\n' ...
'psidot = wz;\\n' ...
'end']);
set_param([mdl '/Pose kinematics'],'Script',code2);

% Pose integrators
for q=1:3
    nm={'x','y','yaw'}; yy=70+(q-1)*100;
    add_block('simulink/Continuous/Integrator',[mdl '/Integrator ' nm{q}], ...
        'InitialCondition','0','Position',[790 yy 835 yy+30]);
end
add_line(mdl,'Command vf/1','Pose kinematics/1');
add_line(mdl,'Command vl/1','Pose kinematics/2');
add_line(mdl,'Command wz/1','Pose kinematics/3');
add_line(mdl,'Integrator yaw/1','Pose kinematics/4');
add_line(mdl,'Pose kinematics/1','Integrator x/1');
add_line(mdl,'Pose kinematics/2','Integrator y/1');
add_line(mdl,'Pose kinematics/3','Integrator yaw/1');

% Scope kecepatan roda dan pose.
add_block('simulink/Signal Routing/Mux',[mdl '/Mux wheel speed'], ...
    'Inputs','4','Position',[500 250 520 350]);
for q=1:4
    add_line(mdl,sprintf('Mecanum inverse kinematics/%d',q), ...
        sprintf('Mux wheel speed/%d',q));
end
add_block('simulink/Sinks/Scope',[mdl '/Scope wheel speed'], ...
    'Position',[600 260 760 350]);
add_line(mdl,'Mux wheel speed/1','Scope wheel speed/1');

add_block('simulink/Signal Routing/Mux',[mdl '/Mux pose'], ...
    'Inputs','3','Position',[900 90 920 180]);
add_line(mdl,'Integrator x/1','Mux pose/1');
add_line(mdl,'Integrator y/1','Mux pose/2');
add_line(mdl,'Integrator yaw/1','Mux pose/3');
add_block('simulink/Sinks/Scope',[mdl '/Scope pose'], ...
    'Position',[990 90 1150 180]);
add_line(mdl,'Mux pose/1','Scope pose/1');

set_param(mdl,'StopTime','12','Solver','ode45');
set_param(mdl,'SimulationCommand','update');
save_system(mdl);
fprintf('Model dibuat: %s.slx\\n',mdl);
fprintf('Jalankan model untuk uji kinematika mecanum ideal.\\n');
