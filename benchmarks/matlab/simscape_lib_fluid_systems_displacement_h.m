function simscape_lib_fluid_systems_displacement_h(output_folder,cases,types)
% 503k 구형 유압 고정·가변 펌프와 모터의 체적 유량, 압력차와 축 토크를 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = [];
end
if nargin < 3
    types = {'FixedPump','FixedMotor','VariablePump','VariableMotor'};
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for entry = types
    kind = entry{1};
    subset = cases;
    if isempty(subset)
        subset = [1:24 35:37];
        if startsWith(kind,'Variable')
            subset = 1:40;
        end
    end
    for k = subset
        run_machine(output_folder,kind,k);
    end
end
end

function run_machine(folder,kind,k)
[~,tag] = fileparts(tempname);
model = ['nuri503k_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
motor = endsWith(kind,'Motor');
variable = startsWith(kind,'Variable');
type = strrep(strrep(kind,'Fixed','Fixed-Displacement '),'Variable','Variable-Displacement ');
lib = ['sh_lib/Pumps and Motors/' type];
rho = 900;
nu = 18e-6;
dp = [1e7 1e7 -1e7 -1e7 0 0 1e7 1e7 1e7 5e4 5e6 5e6 5e6 5e6 5e6 0 1e7 5e6 1e7 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 5e6 3e6 6e6 10 4e6 4e6 4e6];
speed = [188 -188 188 -188 0 188 0 1 5 188 100 100 100 100 100 0 0 0 188 -100 0.01 1e-4 1e-6 1e-9 100 100 100 100 100 100 100 100 100 100 0.001 77 -56 100 80 80];
pa = 1e5 + max(dp(k),0);
pb = 1e5 - min(dp(k),0);
params = {};
if k == 12
    rho = 870;
    nu = 30e-6;
elseif k == 13
    if variable
        params = {'D_max','18'};
    else
        params = {'D','18'};
    end
elseif k == 14
    params = {'w_nominal','125','pr_nominal','8e6','dens_nominal','830','visc_nominal','24','efficiency_vol','0.82'};
elseif k == 15
    params = {'torque_pressure_coeff','1e-6','no_load_torque','0.4'};
elseif ismember(k,[33 34 39 40])
    params = {'mdl_type','2'};
    if k == 40
        params = [params {'cntrl_mem_tab','[-.005 -.001 0 .003 .008]','displ_tab','[-24 -9 0 18 24]','displacement_threshold','1.5'}];
    end
elseif k == 35
    params = {'w_nominal','125'};
elseif k == 36
    params = {'efficiency_vol','1','no_load_torque','0','torque_pressure_coeff','0'};
elseif k == 38
    params = {'stroke_max','0.01','displacement_threshold','3'};
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa),'constant_unit','Pa');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb),'constant_unit','Pa');
if ismember(k,[16 17 18])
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
if ismember(k,[19 20 32 34])
    a = 'a';
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'],{'resistance','2e9'},{'aa',a},{'L1','R1'},{},[]};
end
blocks{end+1} = {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{a,'b'},{'L1','R1'},{},4};
pins = {'R1','R2','L1'};
signals = {};
if variable
    pins{3} = 'L2';
    signals = {'control'};
    if ismember(k,[31 32 33 34 38 39 40])
        amp = 0.007;
        if k >= 39
            amp = 0.011;
        end
        add_block([PS 'PS Sine Wave'],[model '/control'],'amplitude',num(amp),'phase','0', ...
            'frequency_SI','1','frequency_SI_unit','Hz','bias','0');
    else
        x = 0.005;
        if k >= 25 && k <= 30
            strokes = [0 -0.005 0.0025 0.008 -0.008 0.00001];
            x = strokes(k-24);
        end
        add_block([PS 'PS Constant'],[model '/control'],'constant',num(x),'constant_unit','m');
    end
end
if motor
    pins = {'L1','L2','R1'};
    if variable
        pins{2} = 'L3';
    end
end
blocks{end+1} = {lib,params,{a,'b','r'},pins,signals,[]};
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','N*m');
set_param([model '/y4_ps'],'Unit','Pa');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
header = 't_s,q_P_m3_s,mdot_P_kg_s,torque_N_m,dp_P_T_Pa';
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_displacement_h_%s_%02d.csv',kind,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%s %d q %.12g T %.12g dp %.12g\n',kind,k,data(26,[2 4 5]));
end
