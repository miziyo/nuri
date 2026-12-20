function simscape_lib_fluid_systems_pneumatic_actuator(output_folder, media, kinds, cases)
% 502k 단동·복동 기체·습공기 작동기. 질량·에너지 유량을 양쪽에서 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    media = {'G','MA'};
end
if nargin < 3
    kinds = {'Single','Double'};
end
if nargin < 4
    cases = 1:5;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for medium = media
    for kind = kinds
        for id = cases
            run_actuator(output_folder,medium{1},kind{1},id);
        end
    end
end
end

function run_actuator(folder,medium,kind,id)
[~,tag] = fileparts(tempname);
model = ['nuri502k_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
air = strcmp(medium,'MA');
pair = strcmp(kind,'Double');
domain = 'Gas';
prefixP = 'p0';
prefixT = 'T0';
flow = {};
supply = {};
indicesA = [1 2];
indicesB = [7 8];
header = 't_s,mdot_A_kg_s,power_A_W,pressure_A_Pa,temperature_A_K,force_N,position_m';
if pair
    header = [header ',mdot_B_kg_s,power_B_W,pressure_B_Pa,temperature_B_K'];
end
if air
    domain = 'Moist Air';
    prefixP = 'p_init';
    prefixT = 'T_init';
    supply = {'temperature_spec','foundation.enum.temperature_spec.specified'};
    flow = {'energy_flow_measure','true','vapor_flow_measure','true'};
    % 습공기 센서의 수증기 유량은 L2에 있고 나머지 유량은 R2, R3에 있다.
    indicesA = [7 1 2];
    header = [header ',vapor_A_kg_s'];
    if pair
        indicesA = [11 1 2];
        indicesB = [12 7 8];
        header = [header ',vapor_B_kg_s'];
    end
end
lib = ['SimscapeFluids_lib/' domain '/Actuators/' kind '-Acting Actuator (' medium ')'];
element = ['fl_lib/' domain '/Elements/'];
sensor = ['fl_lib/' domain '/Sensors/'];
ME = 'fl_lib/Mechanical/';
label = @(block) [block ' (' medium ')'];
pressure = @(p,T) [supply, {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p, ...
    'reservoir_pressure_unit','Pa','reservoir_temperature',T,'reservoir_temperature_unit','K','area_A','0.01'}];
loss = {'delta_p_nominal','5000','delta_p_nominal_unit','Pa','mdot_nominal','0.001','area','0.01','laminar_fraction','0.2'};
x = '0.02';
speed = '0.02';
orientation = 'foundation.enum.MechOrientationTranslational.Positive';
Ta = '305';
Tb = '300';
if id == 2
    x = '-0.02';
    speed = '-0.02';
    orientation = 'foundation.enum.MechOrientationTranslational.Negative';
elseif id == 3
    x = '0.093834';
elseif id == 4
    Ta = '345';
    Tb = '335';
end
params = {'mech_orientation',orientation,'x0',x,'stiff_coeff','1e8'};
suffix = '';
if pair
    suffix = '_A';
    params = [params, {'piston_area_B','0.007',[prefixP '_B'],'0.24',[prefixT '_B'],'300'}];
end
params = [params, {[prefixP suffix],'0.4',[prefixT suffix],'305'}];
if id == 4
    params = [params, {['dead_volume' suffix],'0.0005','area_A','0.001'}];
    if pair
        params = [params, {'dead_volume_B','0.0002','area_B','0.002'}];
    end
elseif id == 5
    params = [params, {'environment_spec','foundation.enum.pressure_spec.specified','environment_pressure','0.15'}];
    if pair
        params = [params, {'single_fluid','false'}];
    end
    if air
        params = [params, {['RH_init' suffix],'0.3'}];
        if pair
            params = [params, {'RH_init_B','0.7'}];
        end
    end
end
blocks = {
    {[element label('Reservoir')], pressure('4e5',Ta), {'n0'}, {'L1'}, {}, []}
    {[sensor label('Flow Rate Sensor')], flow, {'n0','ia'}, {'L1','R1'}, {}, indicesA}
    {[element label('Flow Resistance')], loss, {'ia','a'}, {'L1','R1'}, {}, []}
    {[sensor label('Pressure & Temperature Sensor')], {'temperature','true'}, {'a'}, {'L1'}, {}, [3 4]}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 5}
    };
if air
    % 059e1과 같은 공개 물성표를 두 챔버와 저수조에 적용한다.
    table = moist_air_basic_models('P0');
    props = 'fl_lib/Moist Air/Utilities/Moist Air Properties (MA)';
    blocks{end+1} = {props, table.blocks{1}.params, {'n0'}, {'R1'}, {}, []};
    if pair && id == 5
        blocks{end+1} = {props, table.blocks{1}.params, {'nb'}, {'R1'}, {}, []};
    end
end
if pair
    blocks{end+1} = {lib, params, {'a','b','r','gr','ha','hb'}, {'L3','R4','R3','L2','L1','R2'}, {}, 6};
    blocks{end+1} = {[element label('Reservoir')], pressure('2.4e5',Tb), {'nb'}, {'L1'}, {}, []};
    blocks{end+1} = {[sensor label('Flow Rate Sensor')], flow, {'nb','ib'}, {'L1','R1'}, {}, indicesB};
    blocks{end+1} = {[element label('Flow Resistance')], loss, {'ib','b'}, {'L1','R1'}, {}, []};
    blocks{end+1} = {[sensor label('Pressure & Temperature Sensor')], {'temperature','true'}, {'b'}, {'L1'}, {}, [9 10]};
else
    blocks{end+1} = {lib, params, {'a','r','gr','ha'}, {'L3','R2','L2','L1'}, {}, 6};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'MinStepSizeMsg','error');
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%s %s %d mdot %g force %g to %g position %g to %g\n',medium,kind,id,data(26,2),min(data(:,6)),max(data(:,6)),min(data(:,7)),max(data(:,7)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_pneumatic_actuator_%s_%s_%d.csv',medium,kind,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
