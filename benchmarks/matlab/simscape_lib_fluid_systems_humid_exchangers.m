function simscape_lib_fluid_systems_humid_exchangers(output_folder,cases,fluids,public_tables)
% 509b 정격 성능으로 크기를 정하는 습공기 열교환기. 보존 포트와 수증기, 응축수, 벽 열량을 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:40;
end
if nargin < 3
    fluids = {'MA-MA','TL-MA'};
end
if nargin < 4
    public_tables = true;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    for domain=fluids
        humid_exchanger(output_folder,k,domain{1},public_tables);
    end
end
end

function humid_exchanger(folder,k,domain,public_tables)
[~,tag] = fileparts(tempname);
model = ['nuri509b_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
fluids = split(domain,'-');
labels = fluids;
family = 'Thermal Liquid - Moist Air/';
if strcmp(domain,'MA-MA')
    family = 'Moist Air/';
    labels = {'MA1','MA2'};
end
F = 'SimscapeFluids_lib/Heat Exchangers/';
E = 'fluids.heat_exchangers.enum.';
kind = erase(domain,'-');
machine = [F family 'System-Level Heat Exchanger (' domain ')'];
drop = [1000;1000];
drop(strcmp(fluids,'TL')) = 10000;
inlet = [333.15 293.15];
pin = [101325;101325];
mass = [0.1;0.1];
temperatures = [341 330;291 303];
initial = [315 300];
params = {};
nominal = any(k==[1 2 3 4 14 16 18 20 22 24]);
if k==14 || k==15
    inlet = fliplr(inlet);
    params = {['operating_condition_' labels{1}],[E 'SystemLevelOperatingCondition' kind '.Heating']};
end
if k==16 || k==17
    mass = [0.21;0.16];
    drop = drop.*[0.4;1.5];
    pin = [230000;170000];
    inlet = [348;296];
    params = {'Q_nominal','2300','Q_nominal_unit','W'};
elseif (k==18 || k==19) && strcmp(domain,'MA-MA')
    % MA1의 출구 온도 입력은 MA2가 MA1으로 열을 보낼 때만 유효하다.
    inlet = fliplr(inlet);
    params = {'operating_condition_MA1',[E 'SystemLevelOperatingConditionMAMA.Heating'], ...
        'capacity_spec_MA1',[E 'SystemLevelCapacitySpec.OutletCondition'],'T_out_nominal_MA1','297.15'};
elseif k==18 || k==19
    params = {['capacity_spec_' labels{1}],[E 'SystemLevelCapacitySpec.OutletCondition'], ...
        ['T_out_nominal_' labels{1}],'329.15'};
elseif k==20 || k==21
    params = {['b_' labels{1}],'0.65',['b_' labels{2}],'0.72', ...
        ['c_' labels{1}],'0.38',['a_' labels{2}],'0.018'};
elseif k==22 || k==23 || k==24
    params = {'wall_thermal_mass','true','mass_wall','0.2','cp_wall','600'};
    if k==23
        params = [params,{'nominal_init_wall','false','T_wall_init','302'}];
    end
end
if k==2 || k==11
    params = [params,{'flow_arrangement',[E 'SystemLevelFlowArrangement' kind '.Parallel']}];
elseif k==3 || k==12
    params = [params,{'flow_arrangement',[E 'SystemLevelFlowArrangement' kind '.Cross']}];
end
if nominal && k~=4 && k~=24
    pressure = [pin pin-drop];
    temperatures = [inlet(1) inlet(1)-6;inlet(2)+6 inlet(2)];
    if k~=2
        pressure(2,:) = fliplr(pressure(2,:));
    else
        temperatures(2,:) = fliplr(temperatures(2,:));
    end
else
    pressure = [201000 200000;150000 150600];
end
if k==6 || k==8
    pressure(1,:) = fliplr(pressure(1,:));
end
if k==7 || k==8
    pressure(2,:) = fliplr(pressure(2,:));
elseif k==9
    initial = [289 340];
elseif k==10
    pressure(:,1) = pressure(:,2)+[40;60];
elseif k==13
    pressure(:,1) = pressure(:,2)+[3400;4200];
end
humidity = [0.001 0.003];
if k==11 || k==12
    humidity = [0.004 0.002];
end
if k==25
    humidity = [0.014 0.006];
elseif k==26
    humidity = [0.001 0.005];
    initial = [340 295];
elseif k>=33
    humidity = [0.001 0.012];
    initial = [276 306];
    temperatures = [278 280;303 310];
    if any(k==[33 34 35 36])
        initial = [315 315];
        humidity = [0.016 0.012];
        temperatures = [337 332;302 310];
        params = {'wall_thermal_mass','true','mass_wall','0.3','cp_wall','510', ...
            'nominal_init_wall','false','T_wall_init','287'};
        if k==35 || k==36
            params = [params,{'flow_arrangement',[E 'SystemLevelFlowArrangement' kind '.Cross']}];
        end
    elseif k>=39
        initial = [277 298];
    end
    if mod(k,2)==0
        pressure = fliplr(pressure);
    end
elseif k>=27
    humidity = [0.016 0.012];
    initial = [315 315];
    temperatures(2,:) = [300 310];
    if k==27 || k==28
        wall = 288+5*(k-27);
        params = {'wall_thermal_mass','true','mass_wall','0.2','cp_wall','600', ...
            'nominal_init_wall','false','T_wall_init',num(wall)};
    elseif k==29 || k==30
        initial = [289 315];
        humidity(1) = 0.001;
        temperatures(1,:) = [293 295];
        if k==30
            pressure = fliplr(pressure);
        end
    elseif k==31 || k==32
        initial = [350 315];
        if k==32
            pressure = fliplr(pressure);
        end
    end
end
blocks = {};
units = {};
columns = 't_s';
ports = {'a1','b1','a2','b2'};
for j=1:2
    label = labels{j};
    p_key = ['p_in_nominal_' label];
    dp_key = ['delta_p_nominal_' label];
    params = [params,{['mdot_nominal_' label],num(mass(j)),p_key,num(pin(j)),[p_key '_unit'],'Pa', ...
        dp_key,num(drop(j)),[dp_key '_unit'],'Pa',['T_in_nominal_' label],num(inlet(j))}];
    if ~nominal
        key = ['p_init_' label];
        params = [params,{['nominal_init_' label],'false',key,num(mean(pressure(j,:))),[key '_unit'],'Pa', ...
            ['T_init_' label],num(initial(j))}];
    end
    water = humidity(j);
    tl = strcmp(fluids{j},'TL');
    L = 'fl_lib/Moist Air/';
    measurement = {'energy_flow_measure','true','vapor_flow_measure','true'};
    area_key = 'area_A';
    if tl
        L = 'fl_lib/Thermal Liquid/';
        measurement = {'energy_flow_measure','true'};
        area_key = 'area';
    else
        spec = 'foundation.enum.HumiditySpec.SpecificHumidity';
        params = [params,{['inlet_humidity_spec_' label],spec,['x_w_in_nominal_' label],num(water)}];
        if ~nominal
            params = [params,{['humidity_spec_' label],spec,['x_w_init_' label],num(water)}];
        end
    end
    suffix = [' (' fluids{j} ')'];
    elements = [L 'Elements/Reservoir' suffix];
    flow = [L 'Sensors/Flow Rate Sensor' suffix];
    sensor = [L 'Sensors/Pressure & Temperature Sensor' suffix];
    monitor = {'pressure','false','temperature','true'};
    for i = 1:2
        index = (j-1)*2+i;
        key = ['n' num2str(index-1)];
        node = ports{index};
        reservoir = {'pressure_spec','foundation.enum.pressure_spec.specified', ...
            'reservoir_pressure',num(pressure(j,i)),'reservoir_pressure_unit','Pa',area_key,'0.01', ...
            'reservoir_temperature',num(temperatures(j,i)),'reservoir_temperature_unit','K'};
        offset = numel(units);
        order = offset + [1 2];
        units = [units,{'kg/s','W'}];
        columns = [columns ',m_' node '_kg_s,phi_' node '_W'];
        if ~tl
            reservoir = [reservoir,{'temperature_spec','foundation.enum.temperature_spec.specified', ...
                'humidity_spec',spec,'reservoir_x_w',num(water*(1-0.65*(k>=31 && k<=36)))}];
            order = offset + [3 1 2];
            units = [units,{'kg/s'}];
            columns = [columns ',vapor_' node '_kg_s'];
        end
        blocks{end+1} = {elements,reservoir,{key},{'L1'},{},[]};
        blocks{end+1} = {flow,measurement,{key,node},{'L1','R1'},{},order};
        units = [units,{'K'}];
        columns = [columns ',T_' node '_K'];
        blocks{end+1} = {sensor,monitor,{node},{'L1'},{},numel(units)};
    end
    if tl
        blocks{end+1} = {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{key},{'R1'},{},[]};
    elseif public_tables
        table = moist_air_basic_models('P0');
        blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{key},{'R1'},{},[]};
    end
end
nout = numel(units);
units = [units,{'W','W','kg/s'}];
columns = [columns ',Q1_W,Q2_W'];
if strcmp(domain,'MA-MA')
    units = [units,{'kg/s'}];
    columns = [columns ',W1_kg_s,W2_kg_s'];
else
    columns = [columns ',W2_kg_s'];
end
blocks{end+1} = {machine,params,ports,{'L1','L2','R1','R2'},{},nout+1:numel(units)};
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','StopTime','0.02');
set_param(model,'MaxStep','0.0001','OutputTimes','linspace(0,0.02,101)');
fprintf('BEGIN %s %d\n',domain,k);
out = sim(model,'TimeOut',70);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(units)+1]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,0.02,101)'))<1e-12);
fprintf('system %s %d m=%.12g Q=%.12g Qf=%.12g\n',domain,k,data(1,2),data(1,nout+2),data(end,nout+2));
file = sprintf('simscape_lib_fluid_systems_humid_exchangers_%s_%02d.csv',kind,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
