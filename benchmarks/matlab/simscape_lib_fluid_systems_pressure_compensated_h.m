function simscape_lib_fluid_systems_pressure_compensated_h(output_folder,cases)
% 503l 압력 보상 펌프의 조절 구간 양 끝, 역회전과 배관 저항.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:24;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for k = cases
    run_machine(output_folder,k);
end
end

function run_machine(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri503l_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
lib = 'sh_lib/Pumps and Motors/Variable-Displacement Pressure-Compensated Pump';
rho = 950;
nu = 18e-6;
dp = [0 5e6 9999999 1e7 10000001 10150000 10300000 10450000 10599999 10600000 10600001 12e6 ...
    -5e6 5e6 1e7 5e6 3e6 3250000 4e6 5e6 10300000 9e6 1e7 11e6];
speed = [188 188 188 188 188 188 188 188 188 188 188 188 188 -188 0 100 80 80 80 0 0 188 188 188];
pa = 1e5 + max(dp(k),0);
pb = 1e5 - min(dp(k),0);
params = {};
if k == 16
    rho = 870;
    nu = 30e-6;
elseif ismember(k,[17 18 19])
    params = {'D_max','3.6e-6','pr_set','3e6','pr_reg','0.5e6','efficiency_vol','0.93', ...
        'efficiency_tot','0.8','w_nominal','120','pr_nominal','3e6','dens_nominal','850','visc_nominal','12'};
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa),'constant_unit','Pa');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb),'constant_unit','Pa');
if ismember(k,[20 21])
    add_block([PS 'PS Sine Wave'],[model '/v'],'amplitude','180','phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias','0');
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
a = 'aa';
if ismember(k,[22 23 24])
    a = 'a';
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'],{'resistance','2e9'},{'aa',a},{'L1','R1'},{},[]};
end
blocks{end+1} = {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{a,'b'},{'L1','R1'},{},4};
blocks{end+1} = {lib,params,{a,'b','r'},{'R1','R2','L1'},{},[]};
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','N*m');
set_param([model '/y4_ps'],'Unit','Pa');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
header = 't_s,q_P_m3_s,mdot_P_kg_s,torque_N_m,dp_P_T_Pa';
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_pressure_compensated_h_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d q %.12g T %.12g dp %.12g\n',k,data(26,[2 4 5]));
end
