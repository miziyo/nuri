function simscape_lib_fluid_systems_phase_exchange(folder, cases, variants, design, substeps)
% 정격 운전점과 정지 유체의 전도 시험. 각 실행은 별도 회로를 쓴다.
if nargin<1 || isempty(folder)
    folder=fullfile(fileparts(mfilename('fullpath')),'..','data');
end
if nargin<2 || isempty(cases)
    cases=1:8;
    if nargin>=4 && design
        cases=[1 3 5 8];
    end
end
if nargin<3
    variants=[];
end
if nargin<4
    design=false;
end
% 별도 세분화 실험은 원본을 덮어쓰지 않도록 간격별 파일 이름을 쓴다.
if nargin<5
    substeps=[];
elseif ~isempty(substeps)
    assert(~design && all(ismember(cases,[2 4 6 7])));
    validateattributes(substeps,{'double'},{'scalar','real','finite','integer','positive'});
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    selected=variants;
    if isempty(selected)
        selected=1:(3+2*ismember(k,[2 4 6 7]));
    end
    for v=selected
        run_case(folder,k,v,design,substeps);
    end
end
end

function run_case(folder,k,v,design,substeps)
library={
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid/System-Level Heat Exchanger (2P-2P)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Gas/Condenser Evaporator (2P-G)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Gas/System-Level Condenser Evaporator (2P-G)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Moist Air/Condenser Evaporator (2P-MA)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Moist Air/System-Level Condenser Evaporator (2P-MA)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Thermal Liquid/Condenser Evaporator (TL-2P)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Thermal Liquid/Plate Condenser Evaporator (TL-2P)'
    'SimscapeFluids_lib/Heat Exchangers/Two-Phase Fluid - Thermal Liquid/System-Level Condenser Evaporator (2P-TL)'
};
[~,name]=fileparts(tempname);
model=['nuri510_' name];
new_system(model);
cleanup=onCleanup(@() close_system(model,0));
num=@(x)sprintf('%.17g',x);
blocks={};
kind={'2P','G','G','MA','MA','TL','TL','TL'};
physical=ismember(k,[2 4 6 7]);
params={};
ports={'n0','n1','n2','n3'};
selectors={'L1','L2','R1','R2'};
inputs={};
units={'W','W'};
table=two_phase_basic_models('P1');
temperature=[320 350 280 420 0.35];
power=[100 60 120];
fluid={'2P',kind{k}};
if k==6 || k==7
    fluid=fliplr(fluid);
end
if physical
    if v==5
        params={'energy_spec_2P','foundation.enum.energy_spec.quality','x_init_2P','0.35'};
    else
        params={'T_init_2P',num(temperature(v))};
    end
    if k==4
        selectors={'L1','L3','R1','R3'};
        params=[params,{'flow_geometry_MA','fluids.heat_exchangers.enum.FlowGeometryMA.InsideTubes',...
            'humidity_spec_MA','foundation.enum.HumiditySpec.SpecificHumidity','x_w_init_MA','0.001'}];
    end
    units{3}='1';
elseif k==1
    params={'h_in_nominal_2P1','2500','h_in_nominal_2P2','900','Q_nominal',num(power(v)/1000)};
else
    params={'h_in_nominal_2P','2500','Q_nominal',num(power(v)/1000)};
    if k==5
        params=[params,{'inlet_humidity_spec_MA','foundation.enum.HumiditySpec.SpecificHumidity','x_w_in_nominal_MA','0.001'}];
    end
end
if k==4 || k==5
    units{end+1}='kg/s';
end
for j=1:2
    label=fluid{j};
    for i=1:2
        key=ports{2*j+i-2};
        p=101325-(i-1)*1000*(1-physical);
        T=293.15;
        if strcmp(label,'2P')
            L='fl_lib/Two-Phase Fluid/';
            spec={'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false'};
            if physical && v==5
                spec=[spec,{'energy_spec','foundation.enum.ReservoirEnergySpec2P.Quality','reservoir_quality','0.35'}];
            elseif physical
                spec=[spec,{'reservoir_temperature',num(temperature(v)),'reservoir_temperature_unit','K'}];
            else
                h=2500;
                p=1e6-(i-1)*1000;
                if j==2
                    h=900;
                    p=1e5-(i-1)*1000;
                end
                spec=[spec,{'energy_spec','foundation.enum.ReservoirEnergySpec2P.Enthalpy','reservoir_enthalpy',num(h)}];
            end
        else
            spec={'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_temperature',num(T),'reservoir_temperature_unit','K'};
            L='fl_lib/Gas/';
            if strcmp(label,'MA')
                L='fl_lib/Moist Air/';
                spec=[spec,{'temperature_spec','foundation.enum.temperature_spec.specified','humidity_spec','foundation.enum.HumiditySpec.SpecificHumidity','reservoir_x_w','0.001'}];
            elseif strcmp(label,'TL')
                L='fl_lib/Thermal Liquid/';
                p=101325-(i-1)*10000*(1-physical);
            end
        end
        spec=[spec,{'reservoir_pressure',num(p),'reservoir_pressure_unit','Pa'}];
        blocks{end+1}={[L 'Elements/Reservoir (' label ')'],spec,{key},{'L1'},{},[]};
    end
    if strcmp(label,'2P')
        blocks{end+1}={[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{key},{'R1'},{},[]};
    elseif strcmp(label,'MA')
        ma=moist_air_basic_models('P0');
        blocks{end+1}={[L 'Utilities/Moist Air Properties (MA)'],ma.blocks{1}.params,{key},{'R1'},{},[]};
    elseif strcmp(label,'TL')
        blocks{end+1}={[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{key},{'R1'},{},[]};
    end
end
blocks{end+1}={library{k},params,ports,selectors,inputs,1:numel(units)};
nuri_lib_fluid_systems_wire(model,blocks);
if k==2 || k==4
    units(1:3)={'1','W','W'};
end
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
if design
    assert(~physical);
    set_param(model,'StopTime','0','OutputOption','RefineOutputTimes','Refine','1',...
        'SimscapeLogType','all','SimscapeLogName','simlog');
    simout=sim(model,'TimeOut',90);
    component=child(simout.simlog,sprintf('b%d',numel(blocks)));
    measurements=[];
    for branch=reshape(childIds(component),1,[])
        node=child(component,branch{1});
        if numChildren(node)>0
            if all(ismember({'h_A','h_B','mdot_A'},childIds(node)))
                measurements=[measurements,read_first(node.h_A,'J/kg'),read_first(node.h_B,'J/kg'),read_first(node.mdot_A,'kg/s')];
            end
        end
    end
    fprintf('rated %d %d %s\n',k,v,mat2str(measurements,15));
    assert(numel(measurements)==6);
    file=fullfile(folder,sprintf('simscape_lib_fluid_systems_phase_rating_%02d_%02d.csv',k,v));
    writematrix(measurements,file);
    return
end
set_param(model,'StopTime','0.001','MaxStep','0.00001','OutputTimes','linspace(0,0.001,101)');
set_param(model,'SaveFormat','StructureWithTime');
stride=1;
if physical
    if k==4 && v>=4
        stride=10;
    end
    if ~isempty(substeps)
        stride=substeps;
    end
    set_param(model,'Solver','ode14x','FixedStep',num(1e-5/stride),'OutputOption','RefineOutputTimes','Refine','1');
end
out=sim(model,'TimeOut',90);
data=out.tout(:);
for signal=out.yout.signals
    data=[data,reshape(squeeze(signal.values),[],numel(data(:,1)))'];
end
data=data(1:stride:end,:);
fprintf('case=%d run=%d Q=%s\n',k,v,mat2str(data(1,:),14));
assert(size(data,1)==101 && all(isfinite(data),'all'));
file=fullfile(folder,sprintf('simscape_lib_fluid_systems_phase_exchange_%02d_%02d.csv',k,v));
if ~isempty(substeps)
    file=fullfile(folder,sprintf('simscape_lib_fluid_systems_phase_refined_%02d_%02d_%02d.csv',k,v,substeps));
end
assert(max(abs(data(:,1)-linspace(0,0.001,101)'))<1e-12);
fid=fopen(file,'w');
assert(fid>=0);
closer=onCleanup(@() fclose(fid));
fprintf(fid,[repmat('%.17e,',1,size(data,2)-1) '%.17e\n'],data');
end

function value=read_first(node,unit)
data=node.series.values(unit);
value=data(1);
end
