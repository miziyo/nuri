function simscape_lib_fluid_systems_linear_actuator(output_folder, kinds, cases)
% 502e 단동·복동 직선 작동기. 두 챔버의 유량, 반력, 변위와 마찰·누설·쿠션을 측정한다.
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
model = ['nuri502e_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
IL = 'fl_lib/Isothermal Liquid/';
ME = 'fl_lib/Mechanical/';
lib = ['SimscapeFluids_lib/Isothermal Liquid/Actuators/' kind '-Acting Actuator (IL)'];
properties = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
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
        params = [params, {'p0_A','3','p0_B','1.2','dead_volume_A','0.005','dead_volume_B','0.004'}];
    else
        params = [params, {'p0','3','dead_volume','0.005'}];
    end
elseif id == 5
    params = [params, {'friction_spec','true','pressure_spec','foundation.enum.pressure_spec.specified', ...
        'environment_pressure','0.15','preload_force','37','Coulomb_coeff','5e-6','breakaway_velocity','0.012'}];
elseif id == 6
    params = [params, {'leakage_spec','true','clearance','5e-5'}];
elseif id == 7
    if strcmp(kind,'Double')
        params = [params, {'cushion_A_spec','true','cushion_B_spec','true','friction_spec','true'}];
    else
        params = [params, {'cushion_spec','true'}];
    end
end
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], pressure('3e6'), {'n0'}, {'L1'}, {}, []}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0',portA}, {'L1','R1'}, {}, 1}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 2}
    };
if strcmp(kind,'Double')
    params = [params, {'piston_area_B','0.007'}];
    blocks{end+1} = {[IL 'Elements/Reservoir (IL)'], pressure('1.2e6'), {'nb'}, {'L1'}, {}, []};
    blocks{end+1} = {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'nb',portB}, {'L1','R1'}, {}, 4};
    blocks{end+1} = {lib, params, {'a','b','r','gr'}, {'L2','R3','R2','L1'}, {}, 3};
    header = 't_s,mdot_A_kg_s,force_N,position_m,mdot_B_kg_s';
else
    blocks{end+1} = {lib, params, {'a','r','gr'}, {'L2','R2','L1'}, {}, 3};
    header = 't_s,mdot_A_kg_s,force_N,position_m';
end
if id == 4
    loss = {'delta_p_nominal','300000','delta_p_nominal_unit','Pa','mdot_nominal','0.2','laminar_fraction','0.2'};
    blocks{end+1} = {[IL 'Elements/Flow Resistance (IL)'], loss, {portA,'a'}, {'L1','R1'}, {}, []};
    if strcmp(kind,'Double')
        blocks{end+1} = {[IL 'Elements/Flow Resistance (IL)'], loss, {portB,'b'}, {'L1','R1'}, {}, []};
    end
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%s %d mdot %g force %g to %g position %g to %g\n',kind,id,data(26,2),min(data(:,3)),max(data(:,3)),min(data(:,4)),max(data(:,4)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_linear_actuator_%s_%d.csv',kind,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
