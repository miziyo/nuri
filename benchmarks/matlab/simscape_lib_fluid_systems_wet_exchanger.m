function simscape_lib_fluid_systems_wet_exchanger(output_folder,cases)
% 509c 열액체와 습공기 열교환기. 일반 형상의 압력 손실, 건조·습윤 열전달, 응축수.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:40;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    wet_exchanger(output_folder,k);
end
end

function wet_exchanger(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri509c_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
fluids = {'TL','MA'};
machine = 'SimscapeFluids_lib/Heat Exchangers/Thermal Liquid - Moist Air/Heat Exchanger (TL-MA)';
E = 'fluids.heat_exchangers.enum.';
pressure = [201000 200000;150000 150600];
temperatures = [341 330;291 303];
initial = [315 300];
humidity = [0 0.003];
start_water = humidity(2);
arrangement = 'Cross';
mixing = 'UnmixedMixed';
params = {'flow_geometry_TL',[E 'FlowGeometryTL.Generic'],'flow_geometry_MA',[E 'FlowGeometryMA.Generic'], ...
    'fouling_factor_TL','0','fouling_factor_MA','0'};
if k>=25
    initial = [282 310];
    temperatures = [278 281;310 315];
    humidity(2) = 0.014;
    start_water = 0.013;
end
if any(k==[2 26])
    arrangement = 'Parallel';
elseif any(k==[3 27])
    arrangement = 'Counter';
elseif any(k==[4 28])
    mixing = 'MixedMixed';
elseif any(k==[5 29])
    mixing = 'UnmixedUnmixed';
elseif any(k==[6 30])
    mixing = 'MixedUnmixed';
elseif any(k==[10 32])
    pressure = [203000 200000;152000 150600];
elseif k==11
    pressure = [200040 200000;150000 150060];
elseif k==12
    humidity(2) = 0.006;
elseif k==13
    initial = [300 315];
    temperatures = [302 310;332 341];
elseif k==14
    pressure(:,1) = pressure(:,2);
elseif k==15
    pressure(2,1) = pressure(2,2);
elseif k==16
    pressure(1,1) = pressure(1,2);
elseif any(k==[17 33])
    params = [params,{'R_wall','0.001','R_wall_unit','K/W'}];
elseif any(k==[18 34])
    params = [params,{'fouling_factor_TL','0.1','fouling_factor_MA','0.2'}];
elseif any(k==[19 35])
    params = [params,{'fin_area_TL','0.4','fin_efficiency_TL','0.4','fin_area_MA','1.2','fin_efficiency_MA','0.7'}];
elseif any(k==[20 36])
    params = [params,{'generic_loss_coeff_TL','20','generic_loss_coeff_MA','5', ...
        'generic_colburn_coeff_TL','[.03 .76 .4]','generic_colburn_coeff_MA','[.027 .71 .35]'}];
elseif any(k==[21 37])
    params = [params,{'generic_volume_TL','0.03','generic_volume_MA','0.075', ...
        'generic_heat_area_TL','1.7','generic_heat_area_MA','3.5'}];
elseif any(k==[22 38])
    params = [params,{'generic_flow_area_TL','0.008','generic_flow_area_MA','0.015'}];
elseif any(k==[23 24 39 40])
    params = [params,{'wall_thermal_mass','true','mass_wall','0.4','cp_wall','600'}];
end
if any(k==[7 9 31])
    pressure(1,:) = fliplr(pressure(1,:));
end
if any(k==[8 9 24 31 40])
    pressure(2,:) = fliplr(pressure(2,:));
end
params = [params,{'flow_arrangement',[E 'FlowArrangementTLMA.' arrangement], ...
    'cross_flow_arrangement',[E 'CrossFlowArrangementTLMA.' mixing]}];
blocks = {};
units = {};
columns = 't_s';
ports = {'a1','b1','a2','b2'};
for j=1:2
    label = fluids{j};
    key = ['p_init_' label];
    params = [params,{key,num(mean(pressure(j,:))),[key '_unit'],'Pa',['T_init_' label],num(initial(j))}];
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
        params = [params,{'humidity_spec_MA',spec,'x_w_init_MA',num(start_water)}];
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
                'humidity_spec',spec,'reservoir_x_w',num(water)}];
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
    else
        table = moist_air_basic_models('P0');
        blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{key},{'R1'},{},[]};
    end
end
nout = numel(units);
units = [units,{'W','W','kg/s'}];
columns = [columns ',Q1_W,Q2_W'];
columns = [columns ',W2_kg_s'];
blocks{end+1} = {machine,params,ports,{'L1','L2','R1','R2'},{},nout+1:numel(units)};
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','StopTime','0.02');
if any(k==[14 15 16])
    set_param(model,'Solver','ode14x','FixedStep','5e-6','OutputOption','RefineOutputTimes','Refine','1');
else
    set_param(model,'MaxStep','0.0001','OutputTimes','linspace(0,0.02,101)');
end
fprintf('BEGIN %d\n',k);
out = sim(model,'TimeOut',70);
data = [out.tout(:),out.yout];
if any(k==[14 15 16])
    assert(size(data,1)==4001);
    data = data(1:40:end,:);
end
assert(isequal(size(data),[101,numel(units)+1]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,0.02,101)'))<1e-12);
fprintf('wet %d m=%.12g Q=%.12g Qf=%.12g\n',k,data(1,2),data(1,nout+2),data(end,nout+2));
file = sprintf('simscape_lib_fluid_systems_wet_exchanger_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
