function simscape_lib_fluid_systems_rotating_single(output_folder, cases)
% 502g 회전하는 단동 실린더의 유입량, 축력, 변위를 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:6;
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
model = ['nuri502g_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
IL = 'fl_lib/Isothermal Liquid/';
ME = 'fl_lib/Mechanical/';
lib = 'SimscapeFluids_lib/Isothermal Liquid/Actuators/Rotating Single-Acting Actuator (IL)';
properties = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
pressure = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',p,'reservoir_pressure_unit','Pa'};
x = '0.02';
speed = '0.008';
orientation = 'foundation.enum.MechOrientationTranslational.Positive';
omega = '400';
if id == 2
    x = '-0.02';
    speed = '-0.008';
    orientation = 'foundation.enum.MechOrientationTranslational.Negative';
elseif id == 3
    omega = '-400';
elseif id == 5
    omega = '0';
elseif id == 6
    x = '0.09765';
end
params = {'mech_orientation',orientation,'x0',x,'stiff_coeff','1e8','dynamic_compressibility','false'};
if id == 4
    params{end} = 'true';
    params = [params, {'p0','3','dead_volume','0.005','area_fluid','1.5e-5','r_fluid','0.075'}];
end
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], pressure('3e6'), {'n0'}, {'L1'}, {}, []}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {'n0','a'}, {'L1','R1'}, {}, 1}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 2}
    {lib, params, {'a','r','gr'}, {'L3','R2','L2'}, {'omega'}, 3}
    };
header = 't_s,mdot_kg_s,force_N,position_m';
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/omega'], ...
    'amplitude',omega,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%d mdot %g force %g to %g position %g to %g\n',id,data(26,2),min(data(:,3)),max(data(:,3)),min(data(:,4)),max(data(:,4)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_rotating_single_%d.csv',id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
