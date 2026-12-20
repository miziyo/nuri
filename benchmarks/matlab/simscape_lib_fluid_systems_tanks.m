function simscape_lib_fluid_systems_tanks(output_folder, variants, cases)
% 504c 탱크의 포트 압력, 저장량, 수위와 열수송을 101개 시각에 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    variants = {'IL','TL'};
end
if nargin < 3
    cases = 1:14;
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
model = ['nuri504c_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
tl = strcmp(name,'TL');
if tl
    base = 'fl_lib/Thermal Liquid/';
    tank = 'SimscapeFluids_lib/Thermal Liquid/Tanks & Accumulators/Tank (TL)';
    enums = 'fluids.thermal_liquid.tanks_accumulators.enum.';
else
    base = 'fl_lib/Isothermal Liquid/';
    tank = 'SimscapeFluids_lib/Isothermal Liquid/Tanks & Accumulators/Tank (IL)';
    enums = 'fluids.isothermal_liquid.tanks_accumulators.enum.';
end
level = '0.75';
area = '1e-4';
height = '0.1';
amplitude = '0.32';
bias = '0';
heat = '0';
air = '0';
supply = '330';
initial = '310';
params = {'tank_area','0.004','level_specify','on','level_priority','High','level_unit','m'};
if id == 2
    amplitude = '-0.45';
    bias = '-0.08';
    level = '1.4';
    area = '0.0003';
    heat = '-350';
    supply = '290';
    params = [params,{'pressure_spec',[enums 'TankPressureSpec.Specified'],'tank_pressure','255000','tank_pressure_unit','Pa'}];
elseif id == 3
    level = '0.77';
    params = [params,{'volume_spec',[enums 'TankVolumeSpec.Table'],'level_TLU','[0 .55 .8 2]', ...
        'volume_TLU','[0 .0012 .002 .008]','g','3.72'}];
elseif id == 4
    amplitude = '0';
    heat = '2500';
elseif id == 5
    params = [params,{'num_inlet',[enums 'NumInlet.Two']}];
    if tl
        params = [params,{'inlet_heights_AB','[.1 .5]','inlet_areas_AB','[1e-4 2e-4]'}];
    else
        params = [params,{'inlet_height_AB','[.1 .5]','inlet_area_AB','[1e-4 2e-4]'}];
    end
elseif id == 6
    amplitude = '20000';
    bias = '110000';
elseif id == 7
    params = [params,{'pressure_spec',[enums 'TankPressureSpec.Variable']}];
elseif id == 8
    air = '0.005';
    heat = '-3000';
    amplitude = '0.42';
    bias = '-0.08';
    params = [params,{'pressure_spec',[enums 'TankPressureSpec.Specified'],'tank_pressure','900000','tank_pressure_unit','Pa'}];
elseif id == 9 || id == 13 || id == 14
    height = '0.96';
    bias = '0.42';
    if id == 13
        amplitude = '0';
        bias = '-0.08';
    elseif id == 14
        amplitude = '0.30';
        bias = '0';
    end
    params = [params,{'level_check','simscape.enum.assert.action.none'}];
elseif id == 10
    level = '0.0005';
    height = '0';
    amplitude = '0.0003';
    heat = '60';
    params = [params,{'pressure_spec',[enums 'TankPressureSpec.Specified'],'tank_pressure','420000','tank_pressure_unit','Pa'}];
elseif id == 11
    level = '0.6';
    initial = '312.7';
    supply = '355';
    amplitude = '0.6';
    bias = '0.15';
    heat = '1000';
    params = [params,{'volume_spec',[enums 'TankVolumeSpec.Table'],'level_TLU','[0 .55 .8 2]', ...
        'volume_TLU','[0 .0012 .002 .008]','pressure_spec',[enums 'TankPressureSpec.Specified'], ...
        'tank_pressure','850000','tank_pressure_unit','Pa'}];
elseif id == 12
    params = [params,{'num_inlet',[enums 'NumInlet.Six']}];
    levels = '[.1 .2 .3 .4 .5 .6]';
    areas = '[1e-4 2e-4 3e-4 4e-4 5e-4 6e-4]';
    if tl
        params = [params,{'inlet_heights_ABCDEF',levels,'inlet_areas_ABCDEF',areas}];
    else
        params = [params,{'inlet_height_ABCDEF',levels,'inlet_area_ABCDEF',areas}];
    end
end
params = [params,{'level',level}];
ports = {'chamber'};
selectors = {'L1'};
wall = 'R1';
if id == 5
    ports{end+1} = 'second';
    selectors{end+1} = 'L2';
elseif id == 12
    ports = {'chamber','node2','node3','node4','node5','node6'};
    selectors = {'L1','L2','L3','R1','R2','R3'};
    wall = 'R4';
else
    params = [params,{'inlet_height_A',height,'inlet_area_A',area}];
end
signals = {};
if id == 7
    signals = {'head'};
    % 탱크 P 입력의 기본 신호 단위는 MPa다. Julia 쪽에서는 Pa로 준다.
    add_wave(model,'head','0.018','0.225');
end
if tl
    params = [params,{'T_I_specify','on','T_I_priority','High','T_I',initial,'T_I_unit','K'}];
    reservoir = {'reservoir_temperature',supply,'reservoir_temperature_unit','K','area',area};
    absolute = {'temperature_measure','foundation.enum.MeasurementReference.absolute'};
    blocks = {
        {[base 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]}
        {[base 'Elements/Reservoir (TL)'],reservoir,{'n0'},{'L1'},{},[]}
        {[base 'Sources/Flow Rate Source (TL)'],{'area',area},{'n0','out'},{'L1','R1'},{'supply'},[]}
        {[base 'Sensors/Flow Rate Sensor (TL)'],{'energy_flow_measure','true'},{'out','chamber'},{'L1','R1'},{},[1 2]}
        {tank,params,[ports {'wall'}],[selectors {wall}],signals,[3 4 5]}
        {[base 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'},{'chamber'},{'L1'},{},[6 7]}
        {'fl_lib/Thermal/Thermal Sensors/Temperature Sensor',absolute,{'wall'},{'L1'},{},8}
        {'fl_lib/Thermal/Thermal Elements/Thermal Reference',{},{'ref'},{'L1'},{},[]}
        {'fl_lib/Thermal/Thermal Sources/Heat Flow Rate Source',{'heat_flow',heat,'heat_flow_unit','W'},{'wall','ref'},{'L1','R1'},{},[]}
    };
    units = {'kg/s','W','m^3','m','K','Pa','K','K'};
    header = 't_s,mdot_kg_s,power_W,volume_m3,level_m,temperature_K,pressure_Pa,port_K,wall_K';
else
    oil = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction',air};
    absolute = {'pressure_measure','foundation.enum.pressure_measure.absolute'};
    reservoir = {};
    blocks = {
        {[base 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]}
        {[base 'Elements/Reservoir (IL)'],reservoir,{'n0'},{'L1'},{},[]}
        {[base 'Sources/Flow Rate Source (IL)'],{},{'n0','out'},{'L1','R1'},{'supply'},[]}
        {[base 'Sensors/Flow Rate Sensor (IL)'],{},{'out','chamber'},{'L1','R1'},{},1}
        {tank,params,ports,selectors,signals,[2 3]}
        {[base 'Sensors/Pressure Sensor (IL)'],absolute,{'chamber'},{'L1'},{},4}
    };
    units = {'kg/s','m^3','m','Pa'};
    header = 't_s,mdot_kg_s,volume_m3,level_m,pressure_Pa';
end
if id == 5
    add_wave(model,'other','-0.25','0.11');
    if tl
        blocks{end+1} = {[base 'Sources/Flow Rate Source (TL)'],{'area','2e-4'},{'n0','second'},{'L1','R1'},{'other'},[]};
        blocks{end+1} = {[base 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'},{'second'},{'L1'},{},[9 10]};
        units = [units {'Pa','K'}];
        header = [header ',second_Pa,second_K'];
    else
        blocks{end+1} = {[base 'Sources/Flow Rate Source (IL)'],{},{'n0','second'},{'L1','R1'},{'other'},[]};
        blocks{end+1} = {[base 'Sensors/Pressure Sensor (IL)'],absolute,{'second'},{'L1'},{},5};
        units{end+1} = 'Pa';
        header = [header ',second_Pa'];
    end
elseif id == 12
    for k = 2:6
        node = sprintf('node%d',k);
        if tl
            blocks{end+1} = {[base 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'}, ...
                {node},{'L1'},{},[2*k+5 2*k+6]};
            units = [units {'Pa','K'}];
            header = [header sprintf(',p%d_Pa,T%d_K',k,k)];
        else
            blocks{end+1} = {[base 'Sensors/Pressure Sensor (IL)'],absolute,{node},{'L1'},{},3+k};
            units{end+1} = 'Pa';
            header = [header sprintf(',p%d_Pa',k)];
        end
    end
elseif id == 6
    blocks{2} = {[base 'Elements/Reservoir (' name ')'],[reservoir,{'pressure_input','true'}],{'n0'},{'L1'},{'supply'},[]};
    loss = {'delta_p_nominal','45000','delta_p_nominal_unit','Pa','mdot_nominal','0.25','laminar_fraction','0.2'};
    if tl
        loss = [loss,{'area',area}];
    end
    blocks{3} = {[base 'Elements/Flow Resistance (' name ')'],loss,{'n0','out'},{'L1','R1'},{},[]};
end
if id == 7
    if tl
        blocks{5}{7} = [3 1 2 4];
    else
        blocks{5}{7} = [3 1 2];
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
p = data(:,5 + 2*tl);
assert(all(p > 5e4) && all(p < 1e6));
fprintf('Tank %s %d pressure %.11g to %.11g Pa\n',name,id,min(p),max(p));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_tanks_%s_%d.csv',name,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end

function add_wave(model,tag,amplitude,bias)
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/' tag], ...
    'amplitude',amplitude,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias',bias);
end
