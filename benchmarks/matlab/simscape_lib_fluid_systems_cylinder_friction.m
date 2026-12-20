function simscape_lib_fluid_systems_cylinder_friction(output_folder)
% 502b 두 실린더 압력과 피스톤 속도에 따른 마찰력을 직접 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for kind = {'IL','IL-PB','TL'}
    run_case(output_folder,kind{1},false);
    run_case(output_folder,kind{1},true);
end
end

function run_case(output_folder,kind,low_pressure)
[~,id] = fileparts(tempname);
model = ['nuri502b_' id];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
fluid = 'Isothermal Liquid';
suffix = 'IL';
if strcmp(kind,'TL')
    fluid = 'Thermal Liquid';
    suffix = 'TL';
end
reservoir = ['fl_lib/' fluid '/Elements/Reservoir (' suffix ')'];
friction = ['SimscapeFluids_lib/' fluid '/Actuators/Auxiliary Components/Cylinder Friction (' kind ')'];
pressure = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p,'reservoir_pressure_unit','Pa'};
pA = '3e6';
pB = '2e6';
params = {};
label = kind;
if low_pressure
    % A의 압력만 환경 압력보다 작을 때 두 게이지 압력을 따로 처리하는지 검증한다.
    pA = '4e4';
    pB = '7e5';
    params = {'pressure_spec','foundation.enum.pressure_spec.specified', ...
        'environment_pressure','0.2','environment_pressure_unit','MPa', ...
        'preload_force','12','breakaway_Coulomb_ratio','1.5', ...
        'breakaway_velocity','0.075','viscous_coeff','50','Coulomb_coeff','4e-6'};
    label = [kind '_low'];
end
blocks = {
    {reservoir, pressure(pA), {'n0'}, {'L1'}, {}, []}
    {reservoir, pressure(pB), {'b'}, {'L1'}, {}, []}
    {friction, params, {'n0','b','r','gr'}, {'L1','R1','R2','L2'}, {}, []}
    };
if strcmp(kind,'IL-PB')
    base = 'fl_lib/Translational/';
    blocks{end+1} = {[base 'Elements/Translational World (PB)'], {}, {'gr'}, {'R1'}, {}, []};
    blocks{end+1} = {[base 'Sources/Translational Velocity Actuator (PB)'], {}, {'gr','s'}, {'L1','R1'}, {'velocity'}, []};
    blocks{end+1} = {[base 'Sensors/Force Sensor (PB)'], {}, {'s','r'}, {'L1','R1'}, {}, 1};
else
    base = 'fl_lib/Mechanical/';
    blocks{end+1} = {[base 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []};
    blocks{end+1} = {[base sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'velocity'}, []};
    blocks{end+1} = {[base 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 1};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/velocity'], ...
    'amplitude','0.2','frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,2]) && all(isfinite(data),'all'));
file = fullfile(output_folder,['simscape_lib_fluid_systems_cylinder_friction_' label '.csv']);
fid = fopen(file,'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'t_s,force_N\n');
fprintf(fid,'%.17e,%.17e\n',data');
end
