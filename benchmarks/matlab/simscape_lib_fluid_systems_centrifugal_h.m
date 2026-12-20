function simscape_lib_fluid_systems_centrifugal_h(output_folder,cases)
% 503n 원심 펌프의 양정과 회전 속도에 따른 토크, 누설 및 유량.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:46;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
% 47번은 R2026a에서 0 차압과 정확한 정지점이 겹치는 특이점 재현용이다.
for k = cases
    run_machine(output_folder,k);
end
end

function run_machine(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri503n_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
lib = 'sh_lib/Pumps and Motors/Centrifugal Pump';
rho = 920;
nu = 18e-6;
dp = [0 5e4 1e5 1.5e5 2e5 2.3e5 2.4e5 2.5e5 3e5 5e5 -1e5 0 1e5 -1e5 0 1e5 -1e5 ...
    0 5e4 1e5 2e5 5e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 0 1e5 2e5];
speed = [ones(1,11)*1770 0 0 0 -1770 -1770 -1770 885 885 885 2800 2800 ones(1,14)*1770]*pi/30;
cutoff = 920*(0.8*326.8-2.136e5*(130/60000)^2);
dp = [dp -1 1 cutoff-1 cutoff+1 1e5 0 -1e5 1e5 3e5 0 0];
speed = [speed ones(1,4)*1770*pi/30 0 0 0 -20 1770*pi/30 0.5 0];
pa = 1e5 + max(dp(k),0);
pb = 1e5 - min(dp(k),0);
params = {};
if k == 23
    rho = 850;
elseif k == 24
    nu = 32e-6;
elseif k == 25
    params = {'c_f','0.95'};
elseif k == 26
    params = {'T_const','0.26','trq_press_coeff','3e-6'};
elseif k == 27 || k == 45
    params = {'leak_resistance','2e8'};
elseif k == 28
    params = {'ref_density','850'};
elseif k == 29
    params = {'design_del','85','ref_velocity','1450'};
elseif k == 30
    params = {'c_1','300','c_2','2e4','c_3','1.2e7','c_4','1e6'};
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa),'constant_unit','Pa');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb),'constant_unit','Pa');
if ismember(k,[41 42 43 47])
    phase = 0.123*(k == 42);
    add_block([PS 'PS Sine Wave'],[model '/v'],'amplitude','185','phase',num(phase), ...
        'frequency_SI','1','frequency_SI_unit','Hz','bias','0');
elseif ismember(k,[31 32 33])
    add_block([PS 'PS Sine Wave'],[model '/v'],'amplitude',num([40 100 150]*(k == [31 32 33])'),'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(speed(k)));
else
    add_block([PS 'PS Constant'],[model '/v'],'constant',num(speed(k)),'constant_unit','rad/s');
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {pressure,{},{'ref','b'},{'R2','L1'},{'pb'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','aa'},{'L1','R2'},{},[1 2]}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'v'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},3}
    };
b = 'b';
if k == 42
    % 별도 압력원 두 개의 반올림 차이로 영차압의 토크 가지가 바뀌지 않게 한다.
    blocks(4) = [];
    b = 'n0';
end
a = 'aa';
if ismember(k,[34 35 36])
    a = 'a';
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'],{'resistance','3e7'},{'aa',a},{'L1','R1'},{},[]};
end
blocks{end+1} = {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{a,b},{'L1','R1'},{},4};
blocks{end+1} = {lib,params,{a,b,'r'},{'R1','R2','L1'},{},[]};
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','N*m');
set_param([model '/y4_ps'],'Unit','Pa');
% 고정 간격으로 압력·속도를 지정하고 매 관측 시점에서 직접 푼다.
set_param(model,'Solver','ode14x','FixedStep','0.01','OutputOption','RefineOutputTimes');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
header = 't_s,q_P_m3_s,mdot_P_kg_s,torque_N_m,dp_P_T_Pa';
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_centrifugal_h_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d q %.12g T %.12g dp %.12g\n',k,data(26,[2 4 5]));
end
