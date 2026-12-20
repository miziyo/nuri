function simscape_lib_fluid_systems_valve_plate(output_folder, cases, families)
% 503j 밸브판 원형 구멍의 개방, 폐쇄와 누설을 유량으로 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:14;
end
if nargin < 3
    families = {'IL','H'};
end
for entry = families
    domain = entry{1};
    for k = cases
        [model,header] = plate_circuit(domain,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_valve_plate_%s_%02d.csv',domain,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: min=%.12g max=%.12g\n',domain,k,min(data(:,2)),max(data(:,2)));
        clear closer cleanup
    end
end
end

function [model,header] = plate_circuit(domain,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
model = sprintf('nuri503j_%s_%d_%d',domain,k,randi(1e9));
new_system(model);
p = [3e6,1e6];
position = 0;
slope = 0.13;
params = {};
if k == 2
    position = pi - 0.115;
elseif k == 3
    slope = 2*pi;
elseif k == 4
    position = -0.15;
    slope = 0.24;
    params = {'phase_angle','0.07'};
elseif k == 5
    position = 2*pi - 0.08;
    slope = 0.24;
    params = {'phase_angle','0.025'};
elseif k == 6 || k == 7
    slope = 0.19;
    if k == 7
        position = pi - 0.18;
    end
    if strcmp(domain,'IL')
        params = {'piston_pitch_radius','0.06','orifice_diameter','0.0072','press_angle','0.09', ...
            'area_leak','4e-9','Cd','0.7','Re_c','240','smoothing_factor','0'};
    else
        params = {'piston_pitch_radius','0.06','orifice_diam','0.0072','pressure_angle','0.09', ...
            'A_leak','4e-9','C_d','0.7','Re_cr','25','tr_slot_angle','0.018','tr_slot_area','2.5e-6'};
    end
elseif k == 8 || k == 9
    position = 0.002;
    slope = 0.02;
    if k == 9
        position = pi - 0.108;
    end
    if strcmp(domain,'IL')
        params = {'smoothing_factor','0.08'};
    else
        params = {'tr_slot_angle','0.006','tr_slot_area','1.5e-6'};
    end
elseif k == 10
    p = [2e6 + 4,2e6];
elseif k == 11
    p = [1.3e6,5e6];
    position = 0.13;
    slope = -0.13;
elseif k == 12
    p = [1e6,1e6];
elseif k == 13
    position = 1.6;
    slope = 0;
elseif k == 14
    position = 4;
    slope = 0;
    p = [1.2e6,1.5e6];
end
PS = 'fl_lib/Physical Signals/Sources/';
add_block([PS 'PS Ramp'],[model '/angle'],'initial_output',num(position), ...
    'initial_output_unit','rad','slope',num(slope),'slope_unit','rad/s');
if strcmp(domain,'IL')
    IL = 'fl_lib/Isothermal Liquid/';
    path = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Auxiliary Components/Valve Plate Orifice (IL)';
    prop = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
    pres = @(v) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(v), ...
        'reservoir_pressure_unit','Pa'};
    blocks = {
        {[IL 'Utilities/Isothermal Liquid Properties (IL)'],prop,{'n0'},{'R1'},{},[]}
        {[IL 'Elements/Reservoir (IL)'],pres(p(1)),{'n0'},{'L1'},{},[]}
        {[IL 'Elements/Reservoir (IL)'],pres(p(2)),{'b'},{'L1'},{},[]}
        {[IL 'Sensors/Flow Rate Sensor (IL)'],{},{'n0','a'},{'L1','R1'},{},1}
        };
    header = 't_s,mdot_kg_s';
else
    H = 'fl_lib/Hydraulic/';
    path = 'sh_lib/Pumps and Motors/Porting Plate Variable Orifice';
    prop = {'density','870','viscosity_kin','2e-5','bulk','1.5e9','alpha','0','suppress_warning','true'};
    add_block([PS 'PS Constant'],[model '/pa'],'constant',num(p(1)),'constant_unit','Pa');
    add_block([PS 'PS Constant'],[model '/pb'],'constant',num(p(2)),'constant_unit','Pa');
    pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
    blocks = {
        {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
        {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
        {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
        {pressure,{},{'ref','b'},{'R2','L1'},{'pb'},[]}
        {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
        };
    header = 't_s,q_m3_s,mdot_kg_s';
end
blocks{end+1} = {path,params,{'a','b'},{'L2','R1'},{'angle'},[]};
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'MinStepSizeMsg','error');
if strcmp(domain,'H')
    set_param([model '/y1_ps'],'Unit','m^3/s');
    set_param([model '/y2_ps'],'Unit','kg/s');
end
end
