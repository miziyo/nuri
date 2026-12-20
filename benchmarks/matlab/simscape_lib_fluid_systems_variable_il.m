function simscape_lib_fluid_systems_variable_il(output_folder)
% 503b 가변 용량 펌프·모터. D = 30 sin(2πt) cm³/rev, ω = 120 rad/s.
% 유량과 구동 토크는 각각 A와 R로 들어가는 방향이 양이다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for name = {'Pump','Motor'}
    model = build_model(name{1});
    cleanup = onCleanup(@() close_system(model,0));
    out = sim(model,'TimeOut',90);
    data = [out.tout(:),out.yout];
    assert(isequal(size(data),[101,3]) && all(isfinite(data),'all'));
    file = fullfile(output_folder,['simscape_lib_fluid_systems_variable_il_' name{1} '.csv']);
    fid = fopen(file,'w');
    assert(fid >= 0);
    closer = onCleanup(@() fclose(fid));
    fprintf(fid,'t_s,mdot_A_kg_s,torque_R_N_m\n');
    fprintf(fid,'%.17e,%.17e,%.17e\n',data');
    clear closer cleanup
end
end

function model = build_model(name)
num = @(value) num2str(value,17);
F = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/';
IL = 'fl_lib/Isothermal Liquid/';
ME = 'fl_lib/Mechanical/';
base_pressure = 3e6;
properties = {'rho_L_atm', num(870), 'beta_L_atm', num(1.5e9), 'beta_L_atm_unit', 'Pa', 'nu_atm', num(2e-5), 'air_fraction', '0'};
base = {'pressure_spec', 'foundation.enum.pressure_spec.specified', 'reservoir_pressure', num(base_pressure), ...
    'reservoir_pressure_unit', 'Pa'};
high = base;
high{4} = num(7e6);
if strcmp(name,'Pump')
    nodesAB = {'a','hp','r','gr'};
    portsAB = {'R3','L2','R1','R2'};
    inlet = 'n0';
else
    nodesAB = {'a','n0','r','gr'};
    portsAB = {'L2','R3','R1','R2'};
    inlet = 'hp';
end
blocks = {
    {[IL 'Utilities/Isothermal Liquid Properties (IL)'], properties, {'n0'}, {'R1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], base, {'n0'}, {'L1'}, {}, []}
    {[IL 'Elements/Reservoir (IL)'], high, {'hp'}, {'L1'}, {}, []}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'], {}, {'gr'}, {'L1'}, {}, []}
    {[IL 'Sensors/Flow Rate Sensor (IL)'], {}, {inlet,'a'}, {'L1','R1'}, {}, 1}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'], {}, {'s','gr'}, {'L1','R2'}, {'speed'}, []}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'], {}, {'s','r'}, {'L1','R1'}, {}, 2}
    {[F 'Variable-Displacement ' name ' (IL)'], {}, nodesAB, portsAB, {'D'}, []}
    };
model = ['nuri503b_' name '_' char(matlab.lang.makeValidName(string(randi(1e9))))];
new_system(model);
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/speed'],'constant','120','constant_unit','rad/s');
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/D'],'amplitude',num(30), ...
    'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','0');
nuri_lib_fluid_systems_wire(model,blocks);
end
