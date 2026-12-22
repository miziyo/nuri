function simscape_lib_fluid_systems_system_exchangers(output_folder,cases,fluids)
% 508c 정격 성능으로 크기를 정하는 세 구간 열교환기. 양쪽 질량·에너지·온도와 열전달률.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:32;
end
if nargin < 3
    fluids = {'G-G','TL-TL','TL-G'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    for domain=fluids
        system_exchanger(output_folder,k,domain{1});
    end
end
end

function system_exchanger(folder,k,domain)
[~,tag] = fileparts(tempname);
model = ['nuri508c_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
fluids = split(domain,'-');
labels = fluids;
family = 'Thermal Liquid - Gas/';
if strcmp(domain,'G-G')
    family = 'Gas/';
    labels = {'G1','G2'};
elseif strcmp(domain,'TL-TL')
    family = 'Thermal Liquid/';
    labels = {'TL1','TL2'};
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
if k>=25
    params = [params,{'wall_thermal_mass','true','mass_wall','0.2','cp_wall','600', ...
        'nominal_init_wall','false','T_wall_init','302'}];
    if k==25 || k==32
        params=[params,{'area_A1','0.004','area_B1','0.007','area_A2','0.018','area_B2','0.014'}];
    elseif k==26
        params=[params,{'area_A1','0.004','area_B1','0.004','area_A2','0.018','area_B2','0.018'}];
    elseif k==27
        params=[params,{['volume_' labels{1}],num(0.007*(1+strcmp(fluids{1},'G')))}];
    elseif k==28
        pressure(:,1)=pressure(:,2);
    elseif k==29
        pressure(:,2)=pressure(:,1)-0.05;
    elseif k==30
        pressure(:,2)=pressure(:,1)+0.001;
    end
    if k==28 || k==29
        initial = [330 290];
    elseif k==31 || k==32
        initial = [295 345];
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
    offset = 6*(j-1);
    tl = strcmp(fluids{j},'TL');
    L = 'fl_lib/Gas/';
    measurement = {};
    area_key = 'area_A';
    if tl
        L = 'fl_lib/Thermal Liquid/';
        measurement = {'energy_flow_measure','true'};
        area_key = 'area';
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
        blocks{end+1} = {elements,reservoir,{key},{'L1'},{},[]};
        blocks{end+1} = {flow,measurement,{key,node},{'L1','R1'},{},offset+(i-1)*3+[1 2]};
        blocks{end+1} = {sensor,monitor,{node},{'L1'},{},offset+i*3};
        units = [units,{'kg/s','W','K'}];
        columns = [columns ',m_' node '_kg_s,phi_' node '_W,T_' node '_K'];
    end
    if tl
        blocks{end+1} = {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{key},{'R1'},{},[]};
    end
end
blocks{end+1} = {machine,params,ports,{'L1','L2','R1','R2'},{},[13 14]};
units = [units,{'W','W'}];
columns = [columns ',Q1_W,Q2_W'];
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','StopTime','0.02');
if k>=28 && k<=30
    set_param(model,'Solver','ode14x','FixedStep','0.000005','OutputOption','RefineOutputTimes','Refine','1');
else
    set_param(model,'MaxStep','0.0001','OutputTimes','linspace(0,0.02,101)');
end
fprintf('BEGIN %s %d\n',domain,k);
out = sim(model,'TimeOut',70);
data = [out.tout(:),out.yout];
if k>=28 && k<=30
    assert(isequal(size(data),[4001,15]) && all(isfinite(data),'all'));
    data = data(1:40:end,:);
end
assert(isequal(size(data),[101,15]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,0.02,101)'))<1e-12);
fprintf('system %s %d m=%.12g Q=%.12g Qf=%.12g\n',domain,k,data(1,2),data(1,14),data(end,14));
file = sprintf('simscape_lib_fluid_systems_system_exchangers_%s_%02d.csv',kind,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
