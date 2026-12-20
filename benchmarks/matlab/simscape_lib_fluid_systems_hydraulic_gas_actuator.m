function simscape_lib_fluid_systems_hydraulic_gas_actuator(output_folder, cases)
% 502r 유압과 기체의 복동 작동기. 변위와 힘, 양쪽 유량과 기체 상태를 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:17;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for id = cases
    run_actuator(output_folder,id);
end
end

function run_actuator(folder,id)
[~,tag] = fileparts(tempname);
model = ['nuri502r_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
lib = 'sh_lib/Hydraulic Cylinders/Double-Acting Actuator (H-G)';
gas = 'fl_lib/Gas/';
properties = {'density','870','viscosity_kin','2e-5','bulk','1.5e9','alpha','0','suppress_warning','true'};
pressure = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p,'reservoir_pressure_unit','Pa'};
x = '0.02';
speed = '0.02';
orientation = 'foundation.enum.MechOrientationTranslational.Positive';
if ismember(id,[2 14 16])
    speed = '-0.02';
    orientation = 'foundation.enum.MechOrientationTranslational.Negative';
elseif id == 3
    % 0.1 m 상한을 약 0.2 mm 넘도록 한다.
    x = '0.093834';
end
params = {'mech_orientation',orientation,'x0',x,'stiff_coeff','1e8','piston_area_B','0.007', ...
    'p0_B','0.6','T0_B','300'};
portA = 'a';
temperature = '300';
pa = '3000000';
if ismember(id,[4 9 10 11 12 15 16])
    params = [params, {'compressibility','true','p0_A','3e6','dead_volume_A','0.005','dead_volume_B','0.002'}];
    portA = 'inlet';
end
if id == 17
    params = [params, {'environment_spec','foundation.enum.pressure_spec.specified','p_environment','0'}];
elseif id >= 13
    params = [params, {'piston_measurement','sh.cylinders.enum.PistonMeasurementSpec.FromZero','x0','0.037'}];
elseif id >= 5
    temperature = '350';
    params = [params, {'environment_spec','foundation.enum.pressure_spec.specified','p_environment','0.15'}];
    if id == 6
        params = [params, {'p_environment','0.22'}];
    elseif id == 7
        params = [params, {'piston_area_A','0.005','piston_area_B','0.0054'}];
    elseif id == 8
        pa = '0';
    elseif id == 10
        params = [params, {'p0_A','1.5e6'}];
    elseif id == 11
        params = [params, {'p0_A','1.5e6','k_sh','1.25'}];
        properties{8} = '0.005';
    elseif id == 12
        params = [params, {'piston_area_A','0.007','piston_area_B','0.0054'}];
    end
end
gasSupply = [pressure('6e5'), {'reservoir_temperature',temperature,'reservoir_temperature_unit','K','area_A','1e-3'}];
resistance = {'delta_p_nominal','1e4','delta_p_nominal_unit','Pa','mdot_nominal','0.002','area','1e-3','laminar_fraction','0.2'};
add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/pa'],'constant',pa,'constant_unit','Pa');
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],properties,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0',portA},{'L1','R2'},{},[1 2]}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 3}
    {lib, params, {'a','b','r','gr','wall'}, {'L2','R4','R3','L1','R2'}, {}, 4}
    {[gas 'Elements/Reservoir (G)'], gasSupply, {'source'}, {'L1'}, {}, []}
    {[gas 'Sensors/Flow Rate Sensor (G)'], {}, {'source','in'}, {'L1','R1'}, {}, [5 6]}
    {[gas 'Elements/Flow Resistance (G)'], resistance, {'in','b'}, {'L1','R1'}, {}, []}
    {[gas 'Sensors/Pressure & Temperature Sensor (G)'], {'temperature','true'}, {'b'}, {'L1'}, {}, [7 8]}
    };
header = 't_s,q_A_m3_s,mdot_A_kg_s,force_N,position_m,mdot_B_kg_s,power_B_W,pressure_B_Pa,temperature_B_K';
if strcmp(portA,'inlet')
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'], ...
        {'resistance','2e9'},{portA,'a'},{'L1','R1'},{},[]};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%d mdot %g force %g to %g position %g to %g\n',id,data(26,3),min(data(:,4)),max(data(:,4)),min(data(:,5)),max(data(:,5)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_hydraulic_gas_actuator_%02d.csv',id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
