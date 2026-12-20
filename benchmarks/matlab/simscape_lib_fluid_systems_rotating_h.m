function simscape_lib_fluid_systems_rotating_h(output_folder, cases)
% 502m 구형 유압 회전관과 회전 실린더의 원심력을 같은 각속도에서 계측한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:20;
end
for k = cases
    [model,header] = rotating_circuit(k);
    cleanup = onCleanup(@() close_system(model,0));
    out = sim(model,'TimeOut',60);
    data = [out.tout(:),out.yout];
    assert(abs(data(end,1)-1)<1e-12,'Incomplete run at t = %.12g',data(end,1));
    assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
    file = sprintf('simscape_lib_fluid_systems_rotating_h_%02d.csv',k);
    fid = fopen(fullfile(output_folder,file),'w');
    assert(fid >= 0);
    closer = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',header);
    fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
    fprintf(fid,fmt,data');
    fprintf('Shaft %d: min=%.12g max=%.12g\n',k,min(data(:,2)),max(data(:,2)));
    clear closer cleanup
end
end

function [model,header] = rotating_circuit(k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri502m_%d_%d',k,randi(1e9));
new_system(model);
speed = [0 200 -200 100 0 0 400 300 0 0 0 50 20 0 0 -300];
amplitude = [0 0 0 0 400 400 0 400 400 1 0 0 300 700 600 0];
drop = [200000 0 0 -200000 0 -30000 -110000 10000 -1 0 0 1 200 -3e5 75000 -5e4];
rho = 870;
nu = 2e-5;
pipe = {};
cylinder = {};
if k >= 7
    pipe = {'area','0.00016','r_B','0.055','C_d','0.7','Re_cr','140'};
    cylinder = {'r_o','0.08','r_i','0.035','r_p','0.04','density','835'};
end
if k == 8 || k == 9 || k == 16
    cylinder = [cylinder,{'or','2'}];
end
if k >= 13 && k <= 16
    rho = 815;
    nu = 5e-5;
end
% 작은 각속도에서 임계 레이놀즈 수와 출구 압력의 효과를 분리한다.
pb = 2e6;
if k >= 17
    speed(k) = 0;
    amplitude(k) = 1;
    drop(k) = 0;
    if k == 17 || k == 19
        pipe{8} = '12';
    else
        pipe{8} = '1500';
    end
    if k >= 19
        pb = 2e5;
    end
end
PS = 'fl_lib/Physical Signals/Sources/';
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pb+drop(k)),'constant_unit','Pa');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb),'constant_unit','Pa');
if amplitude(k) == 0
    add_block([PS 'PS Constant'],[model '/W'],'constant',num(speed(k)),'constant_unit','rad/s');
else
    add_block([PS 'PS Sine Wave'],[model '/W'],'amplitude',num(amplitude(k)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(speed(k)));
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
% 회전관의 R2가 축 쪽 A, L1이 바깥쪽 B, R1은 각속도 입력이다.
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {pressure,{},{'ref','b'},{'R2','L1'},{'pb'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {'sh_lib/Pipelines/Rotating Pipe',pipe,{'a','b'},{'R2','L1'},{'W'},[]}
    {[ME 'Translational Elements/Mechanical Translational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'],{},{'r','gr'},{'L1','R1'},{},3}
    {'sh_lib/Hydraulic Cylinders/Centrifugal Force in Rotating Cylinder',cylinder,{'gr','r'},{'L2','R1'},{'W'},[]}
    };
header = 't_s,q_m3_s,mdot_kg_s,force_N';
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'Solver','ode14x','FixedStep','0.01','OutputOption','RefineOutputTimes','Refine','1');
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','N');
end
