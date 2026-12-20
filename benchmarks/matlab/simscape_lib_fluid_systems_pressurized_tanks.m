function simscape_lib_fluid_systems_pressurized_tanks(output_folder, variants, cases)
% 504d 기체로 가압한 액체 탱크. 두 상의 압력·열유량과 수위 변화를 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    variants = {'IL','TL'};
end
if nargin < 3
    cases = 1:10;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for name = variants
    for id = cases
        run_tank(output_folder,name{1},id);
    end
end
end

function run_tank(folder,name,id)
[~,tag] = fileparts(tempname);
model = ['nuri504d_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
tl = strcmp(name,'TL');
gas = 'fl_lib/Gas/';
if tl
    base = 'fl_lib/Thermal Liquid/';
    tank = 'SimscapeFluids_lib/Thermal Liquid/Tanks & Accumulators/Tank (G-TL)';
    enums = 'fluids.thermal_liquid.tanks_accumulators.enum.';
else
    base = 'fl_lib/Isothermal Liquid/';
    tank = 'SimscapeFluids_lib/Isothermal Liquid/Tanks & Accumulators/Tank (G-IL)';
    enums = 'fluids.isothermal_liquid.tanks_accumulators.enum.';
end
total = '0.009';
level = '0.75';
area = '1e-4';
height = '0.1';
amplitude = '0.32';
bias = '0';
heatGas = '0';
heatLiquid = '0';
air = '0';
supply = '330';
pressure = '250000';
temperature = '300';
initial = '310';
extra = {};
if id == 2
    amplitude = '-0.44';
    bias = '0.10';
    area = '0.0003';
    heatLiquid = '-900';
    heatGas = '-18';
    supply = '285';
    pressure = '600000';
    temperature = '342';
    air = '0.005';
elseif id == 3
    amplitude = '0';
    heatLiquid = '1500';
    heatGas = '35';
elseif id == 4
    gasSupply = '265000';
elseif id == 5
    gasSupply = '220000';
    heatLiquid = '840';
    heatGas = '16';
    amplitude = '-0.28';
elseif id == 6
    amplitude = '36000';
    bias = '265000';
elseif id == 7
    level = '0.77';
    extra = {'volume_spec',[enums 'TankVolumeSpec.Table'],'level_TLU','[0 .55 .8 2]', ...
        'volume_TLU','[0 .0012 .002 .008]','g','3.72'};
elseif id == 8
    total = '0.0034';
    heatGas = '4';
    amplitude = '0.20';
elseif id == 9
    extra = {'num_inlet',[enums 'NumInlet.Two'],'inlet_heights_A2B2','[.1 .5]','inlet_areas_A2B2','[1e-4 2e-4]'};
elseif id == 10
    height = '0';
    level = '0.0015';
    amplitude = '0.0009';
    heatLiquid = '45';
    heatGas = '-12';
    initial = '292';
end
params = {'volume_total',total,'volume_total_unit','m^3','tank_area','0.004','inlet_areas_A1B1','[0.001 0.001]', ...
    'level_specify','on','level_priority','High','level',level,'level_unit','m', ...
    'p_gas_specify','on','p_gas_priority','High','p_gas',pressure,'p_gas_unit','Pa', ...
    'T_gas_specify','on','T_gas_priority','High','T_gas',temperature,'T_gas_unit','K'};
params = [params extra];
ports = {'g1','g2','chamber'};
selectors = {'L1','L2','L3'};
if id == 9
    ports{end+1} = 'second';
    selectors{end+1} = 'L4';
else
    params = [params,{'inlet_height_A2',height,'inlet_area_A2',area}];
end
ports{end+1} = 'gas_wall';
selectors{end+1} = 'R1';
absolute = {'temperature_measure','foundation.enum.MeasurementReference.absolute'};
sensor = 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor';
thermal = 'fl_lib/Thermal/Thermal Sources/Heat Flow Rate Source';
if tl
    params = [params,{'T_liquid_specify','on','T_liquid_priority','High','T_liquid',initial,'T_liquid_unit','K'}];
    reservoir = {'reservoir_temperature',supply,'reservoir_temperature_unit','K','area',area};
    blocks = {
        {[base 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]}
        {[base 'Elements/Reservoir (TL)'],reservoir,{'n0'},{'L1'},{},[]}
        {[base 'Sources/Flow Rate Source (TL)'],{'area',area},{'n0','out'},{'L1','R1'},{'supply'},[]}
        {[base 'Sensors/Flow Rate Sensor (TL)'],{'energy_flow_measure','true'},{'out','chamber'},{'L1','R1'},{},[1 2]}
        {tank,params,[ports {'wall'}],[selectors {'R2'}],{},[3 4]}
        {[base 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'},{'chamber'},{'L1'},{},[5 6]}
        {sensor,absolute,{'wall'},{'L1'},{},7}
        {thermal,{'heat_flow',heatLiquid,'heat_flow_unit','W'},{'wall','ref'},{'L1','R1'},{},[]}
    };
    units = {'kg/s','W','m^3','m','Pa','K','K'};
    header = 't_s,mdot_kg_s,power_W,volume_m3,level_m,pressure_Pa,port_K,wall_K';
else
    oil = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction',air};
    pressureSensor = {'pressure_measure','foundation.enum.pressure_measure.absolute'};
    reservoir = {};
    blocks = {
        {[base 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]}
        {[base 'Elements/Reservoir (IL)'],reservoir,{'n0'},{'L1'},{},[]}
        {[base 'Sources/Flow Rate Source (IL)'],{},{'n0','out'},{'L1','R1'},{'supply'},[]}
        {[base 'Sensors/Flow Rate Sensor (IL)'],{},{'out','chamber'},{'L1','R1'},{},1}
        {tank,params,ports,selectors,{},[2 3]}
        {[base 'Sensors/Pressure Sensor (IL)'],pressureSensor,{'chamber'},{'L1'},{},4}
    };
    units = {'kg/s','m^3','m','Pa'};
    header = 't_s,mdot_kg_s,volume_m3,level_m,pressure_Pa';
end
idx = numel(units);
blocks{end+1} = {[gas 'Sensors/Pressure & Temperature Sensor (G)'],{'temperature','true'},{'g1'},{'L1'},{},idx+[1 2]};
blocks{end+1} = {sensor,absolute,{'gas_wall'},{'L1'},{},idx+3};
blocks{end+1} = {'fl_lib/Thermal/Thermal Elements/Thermal Reference',{},{'ref'},{'L1'},{},[]};
blocks{end+1} = {thermal,{'heat_flow',heatGas,'heat_flow_unit','W'},{'gas_wall','ref'},{'L1','R1'},{},[]};
units = [units {'Pa','K','K'}];
header = [header ',gas_Pa,gas_port_K,gas_K'];
if id == 4 || id == 5
    src = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',gasSupply, ...
        'reservoir_pressure_unit','Pa','reservoir_temperature','315','reservoir_temperature_unit','K','area_A','1e-3'};
    loss = {'delta_p_nominal','1e4','delta_p_nominal_unit','Pa','mdot_nominal','0.002','area','1e-3','laminar_fraction','0.2'};
    blocks{end+1} = {[gas 'Elements/Reservoir (G)'],src,{'other'},{'L1'},{},[]};
    blocks{end+1} = {[gas 'Sensors/Flow Rate Sensor (G)'],{},{'other','return'},{'L1','R1'},{},idx+[4 5]};
    blocks{end+1} = {[gas 'Elements/Flow Resistance (G)'],loss,{'return','g2'},{'L1','R1'},{},[]};
    units = [units {'kg/s','W'}];
    header = [header ',gas_mdot_kg_s,gas_power_W'];
else
    blocks{end+1} = {[gas 'Elements/Cap (G)'],{},{'g2'},{'L1'},{},[]};
end
if id == 6
    blocks{2} = {[base 'Elements/Reservoir (' name ')'],[reservoir,{'pressure_input','true'}],{'n0'},{'L1'},{'supply'},[]};
    loss = {'delta_p_nominal','45000','delta_p_nominal_unit','Pa','mdot_nominal','0.25','laminar_fraction','0.2'};
    if tl
        loss = [loss,{'area',area}];
    end
    blocks{3} = {[base 'Elements/Flow Resistance (' name ')'],loss,{'n0','out'},{'L1','R1'},{},[]};
elseif id == 9
    add_wave(model,'other','-0.25','0.11');
    if tl
        blocks{end+1} = {[base 'Sources/Flow Rate Source (TL)'],{'area','2e-4'},{'n0','second'},{'L1','R1'},{'other'},[]};
        blocks{end+1} = {[base 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'},{'second'},{'L1'},{},idx+[4 5]};
        units = [units {'Pa','K'}];
        header = [header ',second_Pa,second_K'];
    else
        blocks{end+1} = {[base 'Sources/Flow Rate Source (IL)'],{},{'n0','second'},{'L1','R1'},{'other'},[]};
        blocks{end+1} = {[base 'Sensors/Pressure Sensor (IL)'],pressureSensor,{'second'},{'L1'},{},idx+4};
        units{end+1} = 'Pa';
        header = [header ',second_Pa'];
    end
end
add_wave(model,'supply',amplitude,bias);
nuri_lib_fluid_systems_wire(model,blocks);
for j = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,j),'Unit',units{j});
end
set_param(model,'MinStepSizeMsg','error');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
p = data(:,idx+2);
assert(all(p > 5e4) && all(p < 1e6));
fprintf('G-%s %d pressure %.11g to %.11g Pa\n',name,id,min(p),max(p));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_pressurized_tanks_%s_%d.csv',name,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end

function add_wave(model,tag,amplitude,bias)
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/' tag], ...
    'amplitude',amplitude,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias',bias);
end
