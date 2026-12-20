function simscape_lib_fluid_systems_thermal_actuator(output_folder, kinds, cases)
% 502i 단동·복동 열액체 작동기. 질량·에너지 유량을 양쪽에서 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    kinds = {'Single','Double'};
end
if nargin < 3
    cases = 1:7;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for kind = kinds
    for id = cases
        run_actuator(output_folder,kind{1},id);
    end
end
end

function run_actuator(folder,kind,id)
[~,tag] = fileparts(tempname);
model = ['nuri502i_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
TL = 'fl_lib/Thermal Liquid/';
ME = 'fl_lib/Mechanical/';
lib = ['SimscapeFluids_lib/Thermal Liquid/Actuators/' kind '-Acting Actuator (TL)'];
properties = nuri_lib_fluid_systems_water();
pressure = @(p,T) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p,'reservoir_pressure_unit','Pa', ...
    'reservoir_temperature',T,'reservoir_temperature_unit','K','area','0.01'};
measure = {'energy_flow_measure','true'};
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
elseif id == 7
    x = '0.0005';
    if strcmp(kind,'Double')
        x = '0.0925';
    end
end
params = {'mech_orientation',orientation,'x0',x,'stiff_coeff','1e8','dynamic_compressibility','false'};
portA = 'a';
portB = 'b';
if id == 4
    % 압축성이 있는 각 챔버에 유동 저항을 두고 초기 압력을 저수조와 맞춘다.
    params{end} = 'true';
    portA = 'inlet';
    portB = 'return';
    if strcmp(kind,'Double')
        params = [params, {'p0_A','3','p0_B','1.2','T0_A','330','T0_B','310','dead_volume_A','0.005','dead_volume_B','0.004'}];
    else
        params = [params, {'p0','3','T0','330','dead_volume','0.005'}];
    end
elseif id == 5
    params = [params, {'friction_spec','true','environment_spec','foundation.enum.pressure_spec.specified', ...
        'environment_pressure','0.15','preload_force','37','Coulomb_coeff','5e-6','breakaway_velocity','0.012'}];
elseif id == 6
    if strcmp(kind,'Double')
        params = [params, {'p_nominal_A','2','p_nominal_B','1.5','T_nominal_A','315','T_nominal_B','320', ...
            'T0_A','315','T0_B','320'}];
    else
        params = [params, {'p_nominal','2','T_nominal','315','T0','315'}];
    end
elseif id == 7
    if strcmp(kind,'Double')
        params = [params, {'cushion_A_spec','true','cushion_B_spec','true','friction_spec','true'}];
    else
        params = [params, {'cushion_spec','true'}];
    end
end
blocks = {
    {[TL 'Utilities/Thermal Liquid Settings (TL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[TL 'Elements/Reservoir (TL)'], pressure('3e6','330'), {'n0'}, {'L1'}, {}, []}
    {[TL 'Sensors/Flow Rate Sensor (TL)'], measure, {'n0',portA}, {'L1','R1'}, {}, [1 2]}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 3}
    };
if strcmp(kind,'Double')
    params = [params, {'piston_area_B','0.007'}];
    blocks{end+1} = {[TL 'Elements/Reservoir (TL)'], pressure('1.2e6','310'), {'nb'}, {'L1'}, {}, []};
    blocks{end+1} = {[TL 'Sensors/Flow Rate Sensor (TL)'], measure, {'nb',portB}, {'L1','R1'}, {}, [5 6]};
    blocks{end+1} = {lib, params, {'a','b','r','gr','ha','hb'}, {'L3','R4','R3','L2','L1','R2'}, {}, 4};
    header = 't_s,mdot_A_kg_s,power_A_W,force_N,position_m,mdot_B_kg_s,power_B_W';
else
    blocks{end+1} = {lib, params, {'a','r','gr','ha'}, {'L3','R2','L2','L1'}, {}, 4};
    header = 't_s,mdot_A_kg_s,power_A_W,force_N,position_m';
end
if id == 4
    loss = {'delta_p_nominal','300000','delta_p_nominal_unit','Pa','mdot_nominal','0.2','area','0.01','laminar_fraction','0.2'};
    blocks{end+1} = {[TL 'Elements/Flow Resistance (TL)'], loss, {portA,'a'}, {'L1','R1'}, {}, []};
    if strcmp(kind,'Double')
        blocks{end+1} = {[TL 'Elements/Flow Resistance (TL)'], loss, {portB,'b'}, {'L1','R1'}, {}, []};
    end
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
if id == 7 && strcmp(kind,'Double')
    % 두 쿠션이 모두 열릴 때 R2026a ode15s는 기본 대조 설정에서 영 유량을 통과하지 못한다.
    set_param(model,'RelTol','1e-9','AbsTol','1e-9','MinStepSizeMsg','error');
end
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%s %d mdot %g force %g to %g position %g to %g\n',kind,id,data(26,2),min(data(:,4)),max(data(:,4)),min(data(:,5)),max(data(:,5)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_thermal_actuator_%s_%d.csv',kind,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
