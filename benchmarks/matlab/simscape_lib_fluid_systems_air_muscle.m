function simscape_lib_fluid_systems_air_muscle(output_folder, cases)
% 502l 공압 인공근육의 길이 변화에 따른 기체 유량, 압력과 장력을 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:11;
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
model = ['nuri502l_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
ME = 'fl_lib/Mechanical/';
gas = 'fl_lib/Gas/';
lib = 'SimscapeFluids_lib/Gas/Actuators/Air Muscle Actuator (G)';
speed = '0.04';
params = {'p_I_specify','on','p_I','0.4','T_I_specify','on','T_I','305'};
if id == 2
    speed = '-0.06';
elseif id == 3
    params = [params, {'actuator_length_init','0.41','braid_length_nom','0.5','turn_count','3.5','t_k','0.4','area_A','0.002'}];
elseif id == 4
    params = [params, {'pressure_spec','fluids.gas.actuators.enum.PressureSpecification.Specified','environment_pressure','0.15'}];
elseif id == 5
    params = [params, {'model_stretch','fluids.gas.actuators.enum.BraidStretching.Elastic'}];
elseif id == 6
    params = [params, {'model_stretch','fluids.gas.actuators.enum.BraidStretching.Elastic','E','6','num_braids','50','braid_strands','4'}];
elseif id == 7
    speed = '-0.03';
    params = [params, {'actuator_length_init','0.37'}];
elseif id == 8
    speed = '0.0028';
    params = [params, {'actuator_length_init','0.632'}];
elseif id == 9
    speed = '0.008';
    params = [params, {'actuator_length_init','0.609'}];
elseif id == 10
    params = [params, {'pressure_spec','fluids.gas.actuators.enum.PressureSpecification.Specified','environment_pressure','0.5'}];
elseif id == 11
    speed = '-0.03';
    params = [params, {'actuator_length_init','0.382'}];
end
supply = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure','400000', ...
    'reservoir_pressure_unit','Pa','reservoir_temperature','305','reservoir_temperature_unit','K','area_A','0.01'};
loss = {'delta_p_nominal','5000','delta_p_nominal_unit','Pa','mdot_nominal','0.001','area','0.01','laminar_fraction','0.2'};
blocks = {
    {[gas 'Elements/Reservoir (G)'], supply, {'n0'}, {'L1'}, {}, []}
    {[gas 'Sensors/Flow Rate Sensor (G)'], {}, {'n0','inlet'}, {'L1','R1'}, {}, [1 2]}
    {[gas 'Elements/Flow Resistance (G)'], loss, {'inlet','a'}, {'L1','R1'}, {}, []}
    {[gas 'Sensors/Pressure & Temperature Sensor (G)'], {'temperature','true'}, {'a'}, {'L1'}, {}, [3 4]}
    {[ME 'Translational Elements/Mechanical Translational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 5}
    {lib, params, {'a','r','gr','h'}, {'L1','R1','L2','L3'}, {}, []}
    };
header = 't_s,mdot_A_kg_s,power_A_W,pressure_A_Pa,temperature_A_K,force_N';
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/speed'], ...
    'amplitude',speed,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'MinStepSizeMsg','error');
if id == 11
    % 수축 경계를 통과할 때 ode15s는 최소 시간 간격에 도달한다. ode45와 ode23tb를 별도 대조했다.
    set_param(model,'Solver','ode45');
end
out = sim(model,'TimeOut',90);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%d mdot %.10g force %.12g to %.12g\n',id,data(26,2),data(1,6),data(51,6));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_air_muscle_%d.csv',id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end
