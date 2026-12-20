function simscape_lib_fluid_systems_thermal_gas_actuator(output_folder, cases)
% 502j 열액체와 기체의 복동 작동기. 기체 온도와 양쪽의 질량 유량을 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:9;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for id = cases
    run_actuator(output_folder,id);
end
end

function run_actuator(folder,id)
[~,tag] = fileparts(tempname);
model = ['nuri502j_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
TL = 'fl_lib/Thermal Liquid/';
ME = 'fl_lib/Mechanical/';
lib = 'SimscapeFluids_lib/Thermal Liquid/Actuators/Double-Acting Actuator (TL-G)';
gas = 'fl_lib/Gas/';
properties = nuri_lib_fluid_systems_water();
pressure = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p,'reservoir_pressure_unit','Pa'};
x = '0.02';
speed = '0.02';
orientation = 'foundation.enum.MechOrientationTranslational.Positive';
if id == 2
    x = '-0.02';
    speed = '-0.02';
    orientation = 'foundation.enum.MechOrientationTranslational.Negative';
elseif id == 3
    % 0.1 m 상한을 약 0.2 mm 넘도록 한다.
    x = '0.093834';
end
params = {'mech_orientation',orientation,'x0',x,'stiff_coeff','1e8','piston_area_B','0.007', ...
    'p0_B','0.6','T0_B','300','compressibility','false'};
portA = 'a';
temperature = '300';
if id == 4
    params{end} = 'true';
    params = [params, {'p0_A','3','T0_A','330','dead_volume_A','0.005','dead_volume_B','0.002'}];
    portA = 'inlet';
elseif id >= 5
    temperature = '350';
    params = [params, {'environment_spec_A','foundation.enum.pressure_spec.specified', ...
        'environment_p_A','0.15','environment_spec_B','foundation.enum.pressure_spec.specified','environment_p_B','0.12'}];
    % 5~9는 양쪽 주변 압력과 피스톤 면적을 각각 바꿔 기준 압력의 영향을 구분한다.
    if id == 6
        params = [params, {'environment_p_B','0.22'}];
    elseif id == 7
        params = [params, {'environment_spec_A','foundation.enum.pressure_spec.atmospheric'}];
    elseif id == 8
        params = [params, {'environment_spec_B','foundation.enum.pressure_spec.atmospheric'}];
    elseif id == 9
        params = [params, {'environment_p_A','0.2','environment_p_B','0.22','piston_area_B','0.0054'}];
    end
end
gasSupply = [pressure('6e5'), {'reservoir_temperature',temperature,'reservoir_temperature_unit','K','area_A','1e-3'}];
resistance = {'delta_p_nominal','1e4','delta_p_nominal_unit','Pa','mdot_nominal','0.002','area','1e-3','laminar_fraction','0.2'};
blocks = {
    {[TL 'Utilities/Thermal Liquid Settings (TL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[TL 'Elements/Reservoir (TL)'], [pressure('3e6'), {'reservoir_temperature','330','area','0.01'}], {'n0'}, {'L1'}, {}, []}
    {[TL 'Sensors/Flow Rate Sensor (TL)'], {'energy_flow_measure','true'}, {'n0',portA}, {'L1','R1'}, {}, [1 2]}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 3}
    {lib, params, {'a','b','r','gr','ha','hb'}, {'L3','R4','R3','L2','L1','R2'}, {}, 4}
    {[gas 'Elements/Reservoir (G)'], gasSupply, {'source'}, {'L1'}, {}, []}
    {[gas 'Sensors/Flow Rate Sensor (G)'], {}, {'source','in'}, {'L1','R1'}, {}, [5 6]}
    {[gas 'Elements/Flow Resistance (G)'], resistance, {'in','b'}, {'L1','R1'}, {}, []}
    {[gas 'Sensors/Pressure & Temperature Sensor (G)'], {'temperature','true'}, {'b'}, {'L1'}, {}, [7 8]}
    };
header = 't_s,mdot_A_kg_s,power_A_W,force_N,position_m,mdot_B_kg_s,power_B_W,pressure_B_Pa,temperature_B_K';
if id == 4
    loss = {'delta_p_nominal','300000','delta_p_nominal_unit','Pa','mdot_nominal','0.2','area','0.01','laminar_fraction','0.2'};
    blocks{end+1} = {[TL 'Elements/Flow Resistance (TL)'], loss, {portA,'a'}, {'L1','R1'}, {}, []};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'MinStepSizeMsg','error');
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%d mdot %g force %g to %g position %g to %g\n',id,data(26,2),min(data(:,4)),max(data(:,4)),min(data(:,5)),max(data(:,5)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_thermal_gas_actuator_%d.csv',id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
