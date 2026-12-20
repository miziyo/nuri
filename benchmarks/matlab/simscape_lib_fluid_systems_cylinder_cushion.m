function simscape_lib_fluid_systems_cylinder_cushion(output_folder, kinds, cases)
% 502c 플런저의 위치, 체크 밸브 압력차, 유동 방향에 따른 쿠션의 유량을 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    kinds = {'IL','IL-PB','TL'};
end
all_cases = nargin < 3;
if all_cases
    cases = 1:5;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
% 역방향, 완전 개방, 부분 개방, 개방 시작 직후와 완전 개방 직전을 측정한다.
% TL은 극소 압력차에서 고정 구멍과 가변 간극의 점성 항이 구분되는 조건도 기록한다.
drop = [-200000,200000,35000,10225,99775,-200,200,1000,100,10];
speed = [0.02,0.02,0.014,0.014,0.02,0.02,0.02,0.014,0.014,0.02];
for k = 1:numel(kinds)
    selected = cases;
    if all_cases && strcmp(kinds{k},'TL')
        selected = 1:10;
    end
    for j = selected
        run_cushion(output_folder,kinds{k},j,drop(j),speed(j));
    end
end
end

function run_cushion(output_folder,kind,id,drop,speed)
[~,tag] = fileparts(tempname);
model = ['nuri502c_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
base = 'Isothermal Liquid';
suffix = 'IL';
if strcmp(kind,'TL')
    base = 'Thermal Liquid';
    suffix = 'TL';
end
fluid = ['fl_lib/' base '/'];
library = ['SimscapeFluids_lib/' base '/Actuators/Auxiliary Components/Cylinder Cushion (' kind ')'];
reservoir = [fluid 'Elements/Reservoir (' suffix ')'];
sensor = [fluid 'Sensors/Flow Rate Sensor (' suffix ')'];
pressure = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num2str(p,17),'reservoir_pressure_unit','Pa'};
inlet = pressure(3e6);
outlet = pressure(3e6-drop);
settings = [fluid 'Utilities/Isothermal Liquid Properties (IL)'];
properties = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
outputs = 1;
measure = {};
if strcmp(kind,'TL')
    settings = [fluid 'Utilities/Thermal Liquid Settings (TL)'];
    properties = nuri_lib_fluid_systems_water();
    inlet = [inlet, {'reservoir_temperature','330','area','0.01'}];
    outlet = [outlet, {'reservoir_temperature','310','area','0.01'}];
    measure = {'energy_flow_measure','true'};
    outputs = [1 2];
end
blocks = {
    {settings, properties, {'n0'}, {'R1'}, {}, []}
    {reservoir, inlet, {'n0'}, {'L1'}, {}, []}
    {reservoir, outlet, {'hp'}, {'L1'}, {}, []}
    {sensor, measure, {'n0','a'}, {'L1','R1'}, {}, outputs}
    };
if strcmp(kind,'IL-PB')
    mech = 'fl_lib/Translational/';
    blocks{end+1} = {library, {}, {'a','hp','gr','r'}, {'L2','L3','L1','R1'}, {}, []};
    blocks{end+1} = {[mech 'Elements/Translational World (PB)'], {}, {'gr'}, {'R1'}, {}, []};
    blocks{end+1} = {[mech 'Sources/Translational Velocity Actuator (PB)'], {}, {'gr','r'}, {'L1','R1'}, {'velocity'}, []};
else
    mech = 'fl_lib/Mechanical/';
    blocks{end+1} = {library, {}, {'a','hp','r','gr'}, {'L2','R2','L1','R1'}, {}, []};
    blocks{end+1} = {[mech 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []};
    blocks{end+1} = {[mech sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'gr','r'}, {'L1','R2'}, {'velocity'}, []};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/velocity'], ...
    'amplitude',num2str(speed,17),'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(outputs)]) && all(isfinite(data),'all'));
fprintf('%s %d mdot %g to %g\n',kind,id,min(data(:,2)),max(data(:,2)));
file = fullfile(output_folder,sprintf('simscape_lib_fluid_systems_cylinder_cushion_%s_%d.csv',kind,id));
fid = fopen(file,'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
if numel(outputs)==2
    fprintf(fid,'t_s,mdot_A_kg_s,energy_A_W\n');
    fprintf(fid,'%.17e,%.17e,%.17e\n',data');
else
    fprintf(fid,'t_s,mdot_A_kg_s\n');
    fprintf(fid,'%.17e,%.17e\n',data');
end
end
