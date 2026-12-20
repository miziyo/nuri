function simscape_lib_fluid_systems_pressure_compensated_il(output_folder,cases)
% 503o 펌프 양정과 조절 포트 차압을 독립적으로 바꾼다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:46;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    run_machine(output_folder,k);
end
end

function run_machine(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri503o_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
F = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/';
IL = 'fl_lib/Isothermal Liquid/';
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
pc = [0 9e6 9988000 9994000 9997000 9999000 1e7 10001000 10003000 10006000 10012000 ...
    10150000 10300000 10450000 10588000 10594000 10597000 10599000 10600000 10601000 ...
    10603000 10606000 10612000 11e6 12e6 10300000 10300000 10300000 10300000 10300000 ...
    10300000 1e7 1e7 10300000 10300000 3250000 10300000 10300000 10300000 10300000];
pc = [pc 10e6 10.6e6 10.3e6 10.3e6 10.3e6 10.3e6];
speed = 120;
pa = 3e6;
pb = 7e6;
rho = 870;
params = {};
if k == 26 || k == 28
    speed = -120;
elseif k == 29
    speed = 0;
elseif k == 30
    pb = pa;
elseif k == 31
    rho = 980;
elseif k == 32
    params = {'smoothing_factor','0'};
elseif k == 33
    params = {'smoothing_factor','0.2'};
elseif k == 34
    params = {'displacement_min','10','displacement_max','20'};
elseif k == 35
    params = {'displacement_min','2.5','displacement_max','10','no_load_torque','1'};
elseif k == 36
    params = {'p_set_differential','3','p_range','0.5','displacement_nominal','25', ...
        'vol_eff_nominal','0.8','mech_eff_nominal','0.9','omega_nominal','1500','p_nominal','8'};
elseif k == 38
    params = {'smoothing_factor','0.2'};
elseif k == 39
    params = {'smoothing_factor','0'};
elseif k >= 40
    tau = [0.1 0.1 0.1 0.02 0.5 0.05 0.1];
    params = {'displacement_dynamics','true','tau',num(tau(k-39))};
    if k == 45
        params = [params,{'smoothing_factor','0.2'}];
    elseif k == 46
        params = [params,{'smoothing_factor','0'}];
    end
end
if k == 27 || k == 28
    pa = 7e6;
    pb = 3e6;
end
prop = {'rho_L_atm',num(rho),'beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
base = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(pa), ...
    'reservoir_pressure_unit','Pa'};
high = base;
high{4} = num(pb);
control = base;
control{4} = num(pa+pc(k));
add_block([PS 'PS Constant'],[model '/speed'],'constant',num(speed),'constant_unit','rad/s');
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'],prop,{'n0'},{'R1'},{},[]}
    {[IL 'Elements/Reservoir (IL)'],base,{'n0'},{'L1'},{},[]}
    {[IL 'Elements/Reservoir (IL)'],high,{'hp'},{'L1'},{},[]}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[IL 'Sensors/Flow Rate Sensor (IL)'],{},{'n0','a'},{'L1','R1'},{},1}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'speed'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},2}
    {[F 'Pressure-Compensated Pump (IL)'],params,{'a','hp','r','gr','x','n0'},{'R3','L3','R1','R2','L1','L2'},{},[]}
    };
if k <= 36
    blocks{end+1} = {[IL 'Elements/Reservoir (IL)'],control,{'x'},{'L1'},{},[]};
else
    add_block([PS 'PS Sine Wave'],[model '/control'],'amplitude','5e5','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz','bias',num(pc(k)));
    blocks{end+1} = {[IL 'Sources/Pressure Source (IL)'],{},{'n0','x'},{'L1','R1'},{'control'},[]};
end
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','kg/s');
set_param([model '/y2_ps'],'Unit','N*m');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
header = 't_s,mdot_A_kg_s,torque_R_N_m';
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_pressure_compensated_il_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,'%.17e,%.17e,%.17e\n',data');
fprintf('%d %.12g %.12g %.12g\n',k,data(1,2),data(26,[2 3]));
end
