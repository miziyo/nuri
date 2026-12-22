function simscape_lib_fluid_systems_heat_exchangers(output_folder,cases,fluids,types)
% 508a R2026a의 제어측 또는 두 유로 열교환기. 모든 포트의 질량·에너지·온도와 열전달률.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:24;
end
if nargin < 3
    fluids = {'G','TL','G-G','G-TL','TL-TL'};
end
if nargin < 4
    types = {'ntu','sd'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    for entry = fluids
        for style = types
            if k<=21 || strcmp(style{1},'ntu')
                exchanger(output_folder,entry{1},style{1},k);
            end
        end
    end
end
end

function exchanger(folder,domain,style,k)
[~,tag] = fileparts(tempname);
model = ['nuri508a_' tag];
cleanup = onCleanup(@() close_system(model,0));
new_system(model);
num = @(x) sprintf('%.17g',x);
specific = strcmp(style,'sd');
fluids = split(domain,'-');
sides = numel(fluids);
family = 'Gas/';
if strcmp(domain,'G-TL')
    family = 'Thermal Liquid - Gas/';
elseif strcmp(fluids{1},'TL')
    family = 'Thermal Liquid/';
end
F = ['SimscapeFluids_lib/Heat Exchangers/' family];
E = 'fluids.heat_exchangers.enum.';
PS = 'fl_lib/Physical Signals/Sources/';
pressure = [201000 200000;150000 150600];
temperatures = [341 330;291 303];
external = [490 600];
external_units = {'W/K','W/(m^2*K)'};
if specific
    name = 'Specific Dissipation Heat Exchanger';
    pressure = [208000 200000;150000 157000];
    params = {'mdot1_TLU','[0.1 0.4 0.8 1.2]','mdot2_TLU','[0.2 0.5 1]', ...
        'SD_TLU','[15 19 21;25 29 31;35 50 65;39 64 76]','SD_TLU_unit','W/K'};
    external = [2070 0.75];
    external_units = {'J/(kg*K)','kg/s'};
else
    name = 'Heat Exchanger';
    params = {'heat_transfer_area_1','1.5','heat_transfer_area_2','0.9','R_wall','0.0004', ...
        'fouling_factor_1','0.0003','fouling_factor_2','0.00009','heat_coeff_1','580'};
    if sides==2
        params = [params,{'heat_coeff_2','810'}];
    end
end
if k==2 || k==4
    pressure(1,:) = fliplr(pressure(1,:));
end
if k==3 || k==4
    pressure(2,:) = fliplr(pressure(2,:));
    external(1+specific) = -external(1+specific);
elseif k==5
    temperatures = [288 295;336 318];
elseif k==6
    temperatures(:) = 310;
elseif k==7
    pressure(:,1) = pressure(:,2) + [80;125];
    external(1+specific) = external(1+specific)/8;
elseif k==8
    pressure(:,2) = pressure(:,1) + [200;150];
    external(1+specific) = external(1+specific)*1.5;
elseif k==9
    temperatures = [365 360;278 284];
    if specific
        params = [params,{'p_ref_in_1','0.16','T_ref_in_1','320'}];
    else
        params = [params,{'pressure_loss_spec_1',[E 'PressureLossSpec.Haaland'], ...
            'heat_transfer_spec_1',[E 'HeatCoeffSpec.Gneilinski']}];
    end
elseif k==10
    params = [params,{'T_nominal_1','312','p_nominal_1','0.18'}];
    if specific
        params = [params,{'mdot_dp_TLU_1','[0.01 0.25 0.45 2 5]', ...
            'p_diff_TLU_1','[100 8000 13000 44000 100000]','p_diff_TLU_1_unit','Pa'}];
    else
        params = [params,{'pressure_loss_spec_1',[E 'PressureLossSpec.TabulatedDarcy'], ...
            'heat_transfer_spec_1',[E 'HeatCoeffSpec.TabulatedNusselt']}];
    end
elseif k==11
    pressure(1,1) = pressure(1,2);
elseif k==12
    pressure(2,1) = pressure(2,2);
    external(1+specific) = 0;
elseif k==13
    if specific
        params = [params,{'mdot_threshold_1','0.03'}];
        pressure(1,1) = 200130;
    else
        params = [params,{'pressure_loss_coeff_1','0.7', ...
            'heat_transfer_spec_1',[E 'HeatCoeffSpec.TabulatedColburn']}];
    end
elseif k==14
    temperatures = [298 326;332 343];
    pressure = fliplr(pressure);
elseif k==16
    pressure = fliplr(pressure);
elseif specific && k>=17
    % 두 유로의 영유량 문턱을 다르게 지정한다.
    first = [3e-4 9e-4 3e-4 9e-4 2e-4];
    second = [7e-4 2e-4 7e-4 2e-4 9e-4];
    params = [params,{'mdot_threshold_1',num(first(k-16))}];
    if sides==2
        params = [params,{'mdot_threshold_2',num(second(k-16))}];
    end
    if k<=18 || k==21
        pressure(1,1) = pressure(1,2);
    end
    if k>=19
        pressure(2,1) = pressure(2,2);
        external(2) = 0;
    end
elseif k==17 || k==18
    params = [params,{'hex_type',[E 'FlowArrangement.ShellTube'],'shell_num',num(k-16)}];
elseif k>=19 && k<=22
    choices = {'MixedMixed','UnmixedUnmixed','MixedUnmixed','UnmixedMixed'};
    params = [params,{'hex_type',[E 'FlowArrangement.Cross'], ...
        'cross_type',[E 'CrossFlowArrangement' erase(domain,'-') '.' choices{k-18}]}];
elseif k==23
    params = [params,{'hex_type',[E 'FlowArrangement.Generic'],'NTU_TLU','[0.2 0.75 1.5 3]', ...
        'CR_TLU','[0 0.6 1]','eff_TLU','[.19 .17 .16; .53 .5 .45; .79 .65 .57; .94 .86 .73]'}];
elseif k==24
    params = [params,{'wall_thermal_mass','true','mass_wall','0.07','cp_wall','540'}];
end
blocks = {};
units = {};
columns = 't_s';
ports = {'a1','b1','a2','b2'};
for j = 1:sides
    id = num2str(j);
    dynamic = any(k==[15 16]);
    params = [params,{['dynamic_compressibility_' id],mat2str(dynamic)}];
    if dynamic
        key = ['p0_' id];
        params = [params,{key,num(mean(pressure(j,:))),[key '_unit'],'Pa'}];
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
machine = [F name ' (' domain ')'];
if sides==1
    for j = 1:2
        add_block([PS 'PS Constant'],[model '/u' num2str(j)],'constant',num(external(j)),'constant_unit',external_units{j});
    end
    source = 'fl_lib/Thermal/Thermal Sources/Temperature Source';
    blocks{end+1} = {source,{'temperature',num(temperatures(2,1)),'temperature_unit','K'},{'h2'},{'L1'},{},[]};
    blocks{end+1} = {machine,params,{'a1','b1','h2'},{'L1','L2','R1'},{'u1','u2'},7,[2 3 1]};
    units = [units,{'W'}];
    columns = [columns ',Q1_W'];
else
    blocks{end+1} = {machine,params,ports,{'L1','L2','R1','R2'},{},[13 14]};
    units = [units,{'W','W'}];
    columns = [columns ',Q1_W,Q2_W'];
end
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','StopTime','0.02');
if dynamic
    set_param(model,'MaxStep','0.0001','OutputTimes','linspace(0,0.02,101)');
else
    set_param(model,'Solver','ode14x','FixedStep','1e-5','OutputOption','RefineOutputTimes','Refine','1');
end
fprintf('BEGIN %s %s %d\n',style,domain,k);
out = sim(model,'TimeOut',50);
data = [out.tout(:),out.yout];
if ~dynamic
    assert(size(data,1)==2001);
    data = data(1:20:end,:);
end
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,0.02,101)'))<1e-12);
fprintf('%s %s %d m=%.12g Q=%.12g Qf=%.12g\n',style,domain,k,data(1,2),data(1,6*sides+2),data(end,6*sides+2));
file = sprintf('simscape_lib_fluid_systems_heat_exchangers_%s_%s_%02d.csv',style,erase(domain,'-'),k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
