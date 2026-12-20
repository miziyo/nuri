function simscape_lib_fluid_systems_network_interfaces(output_folder, pairs, cases)
% 505a 다섯 유체 경계의 질량·에너지 유량과 연결 압력·온도를 양방향으로 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    pairs = {'TL_IL','G_MA','2P_TL','2P_G','2P_MA'};
end
if nargin < 3
    cases = 1:8;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for pair = pairs
    last = 3;
    if endsWith(pair{1},'_MA')
        last = 8;
    elseif strcmp(pair{1},'TL_IL')
        last = 4;
    end
    for id = cases(cases <= last)
        run_interface(output_folder,pair{1},id);
    end
end
end

function run_interface(folder,pair,id)
[~,tag] = fileparts(tempname);
model = ['nuri505a_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
names = strsplit(pair,'_');
left = names{1};
right = names{2};
interface = ['SimscapeFluids_lib/Fluid Network Interfaces/Interface (' strrep(pair,'_','-') ')'];
sensor = @(media,kind) ['fl_lib/' section(media) '/Sensors/' kind ' (' media ')'];
element = @(media,kind) ['fl_lib/' section(media) '/Elements/' kind ' (' media ')'];
temperature = @(value) {'reservoir_temperature',value,'reservoir_temperature_unit','K'};
bias = {'190000','210000','200000'};
amplitude = {'5000','5000','12500'};
wave = min(id,3);
area = '0.001';
boundaryPorts = {'L1','R1'};
boundaryInput = {};
delta = '10000';
mass = '0.002';
measureA = {};
measureB = {};
indicesB = [5 6];
source = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure','2e5','reservoir_pressure_unit','Pa'};
sink = {'pressure_input','true'};
params = {'area',area};
stateDomain = right;
stateNode = 'right';
temp = '450';
if strcmp(pair,'TL_IL') || strcmp(pair,'2P_TL')
    temp = '330';
    mass = '0.2';
elseif strcmp(pair,'G_MA')
    temp = '320';
end
blocks = {};
if strcmp(left,'2P')
    table = two_phase_basic_models('P1');
    blocks{end+1} = {'fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)',table.blocks{1}.params,{'n0'},{'R1'},{},[]};
    source = [{'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false', ...
        'reservoir_pressure','200000','reservoir_pressure_unit','Pa','area_A',area, ...
        'energy_spec','foundation.enum.ReservoirEnergySpec2P.Temperature'},temperature(temp)];
elseif strcmp(left,'TL')
    source = [source,temperature(temp),{'area',area}];
    measureA = {'energy_flow_measure','true'};
    stateDomain = 'TL';
    stateNode = 'left';
else
    source = [source,temperature(temp),{'area_A',area}];
end
header = 't_s,mdot_left_kg_s,power_left_W,pressure_Pa,temperature_K,mdot_right_kg_s';
if strcmp(right,'IL')
    properties = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
    blocks{end+1} = {'fl_lib/Isothermal Liquid/Utilities/Isothermal Liquid Properties (IL)',properties,{'right'},{'R1'},{},[]};
    params = {'area_TL',area,'T_interface','310','T_interface_unit','K'};
    if id == 4
        params = {'area_TL',area,'temperature_spec','foundation.enum.constant_controlled.controlled'};
        boundaryInput = {'setting'};
        add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/setting'], ...
            'amplitude','4','amplitude_unit','K','frequency_SI','2','frequency_SI_unit','Hz', ...
            'phase','0','bias','310','bias_unit','K');
    end
    indicesB = 5;
else
    header = [header ',power_right_W'];
end
if strcmp(right,'TL') || strcmp(left,'TL')
    blocks{end+1} = {'fl_lib/Thermal Liquid/Utilities/Thermal Liquid Settings (TL)', ...
        nuri_lib_fluid_systems_water(),{stateNode},{'R1'},{},[]};
end
if strcmp(right,'TL')
    sink = [sink,temperature('315'),{'area',area}];
    measureB = {'energy_flow_measure','true'};
elseif strcmp(right,'G')
    sink = [sink,temperature('435'),{'area_A',area}];
elseif strcmp(right,'MA')
    table = moist_air_basic_models('P0');
    blocks{end+1} = {'fl_lib/Moist Air/Utilities/Moist Air Properties (MA)',table.blocks{1}.params,{'right'},{'R1'},{},[]};
    specific = {'humidity_spec','foundation.enum.HumiditySpec.SpecificHumidity'};
    switch id
        case 4
            relative = '0.25';
            if strcmp(left,'2P')
                relative = '0.005';
            end
            params = [params,{'humidity_spec','foundation.enum.HumiditySpec.RelativeHumidity','RH_interface',relative}];
        case 5
            params = [params,{'humidity_spec','foundation.enum.HumiditySpec.MoleFraction','y_w_interface','0.008'}];
        case 6
            params = [params,{'humidity_spec','foundation.enum.HumiditySpec.HumidityRatio','HR_interface','0.006'}];
        case 7
            wet = '305';
            if strcmp(left,'2P')
                wet = '360';
            end
            params = [params,{'humidity_spec','foundation.enum.HumiditySpec.WetBulbTemperature', ...
                'Tw_interface',wet,'Tw_interface_unit','K'}];
        case 8
            params = [params,specific,{'humidity_input','true'}];
            boundaryInput = {'setting'};
            add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/setting'], ...
                'amplitude','0.002','frequency_SI','2','frequency_SI_unit','Hz','phase','0','bias','0.006');
        otherwise
            params = [params,specific,{'x_w_interface','0.005'}];
    end
    back = '435';
    if strcmp(left,'G')
        back = '310';
    end
    sink = [sink,temperature(back),{'area_A',area,'temperature_spec','foundation.enum.temperature_spec.specified'}, ...
        specific,{'reservoir_x_w','0.01'}];
    measureB = {'energy_flow_measure','true','vapor_flow_measure','true'};
    indicesB = [7 5 6];
    header = [header ',vapor_right_kg_s'];
end
loss = {'delta_p_nominal',delta,'delta_p_nominal_unit','Pa','mdot_nominal',mass,'laminar_fraction','0.2'};
if ~strcmp(right,'IL')
    loss = [loss,{'area',area}];
end
blocks{end+1} = {element(left,'Reservoir'),source,{'n0'},{'L1'},{},[]};
blocks{end+1} = {sensor(left,'Flow Rate Sensor'),measureA,{'n0','left'},{'L1','R1'},{},[1 2]};
blocks{end+1} = {interface,params,{'left','right'},boundaryPorts,boundaryInput,[]};
blocks{end+1} = {sensor(stateDomain,'Pressure & Temperature Sensor'),{'temperature','true'},{stateNode},{'L1'},{},[3 4]};
blocks{end+1} = {sensor(right,'Flow Rate Sensor'),measureB,{'right','out'},{'L1','R1'},{},indicesB};
blocks{end+1} = {element(right,'Flow Resistance'),loss,{'out','return'},{'L1','R1'},{},[]};
blocks{end+1} = {element(right,'Reservoir'),sink,{'return'},{'L1'},{'pressure'},[]};
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/pressure'], ...
    'amplitude',amplitude{wave},'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias',bias{wave});
nuri_lib_fluid_systems_wire(model,blocks);
% 2P의 에너지 유량은 기본 출력이 kW이므로 두 센서 모두 출력 단위를 명시한다.
set_param([model '/y2_ps'],'Unit','W');
if ~strcmp(right,'IL')
    set_param([model '/y6_ps'],'Unit','W');
end
set_param(model,'MinStepSizeMsg','error');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(strsplit(header,','))]) && all(isfinite(data),'all'));
fprintf('%s %d mdot %g to %g T %g to %g\n',pair,id,min(data(:,2)),max(data(:,2)),min(data(:,5)),max(data(:,5)));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_network_interfaces_%s_%d.csv',pair,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[strjoin(repmat({'%.17e'},1,size(data,2)),',') '\n'],data');
end

function name = section(media)
switch media
    case '2P'
        name = 'Two-Phase Fluid';
    case 'MA'
        name = 'Moist Air';
    case 'G'
        name = 'Gas';
    case 'TL'
        name = 'Thermal Liquid';
    case 'IL'
        name = 'Isothermal Liquid';
end
end
