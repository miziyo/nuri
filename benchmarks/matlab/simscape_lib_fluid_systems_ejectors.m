function simscape_lib_fluid_systems_ejectors(output_folder, cases, fluids)
% 506d 기체·습공기 이젝터. 주유동, 흡입구, 디퓨저의 질량·에너지·수분 유량과 온도.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:32;
end
if nargin < 3
    fluids = {'G','MA'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    for entry = fluids
        simulate_ejector(output_folder,entry{1},k);
    end
end
end

function simulate_ejector(folder,domain,k)
[~,tag] = fileparts(tempname);
model = ['nuri506d_' tag];
cleanup = onCleanup(@() close_system(model,0));
new_system(model);
ma = strcmp(domain,'MA');
num = @(x) sprintf('%.17g',x);
family = 'Gas/';
if ma
    family = 'Moist Air/';
end
L = ['fl_lib/' family];
F = ['SimscapeFluids_lib/' family 'Turbomachinery/'];
area = 0.01*ones(1,3);
T = [340 318 310];
humidity = [0.004 0.003 0.011];
pressure = [6 1.1 1]*1e5;
params = {};
if k <= 12
    discharge = [1.1 0.65 0.8 0.92 1 1.05 1.15 1.2 1.25 1.3 1.35 1.4];
    pressure(2) = 1e5*discharge(k);
elseif k <= 21
    supply = [1.5 2 3 4 8 12 18 25 40];
    pressure(1) = 1e5*supply(k-12);
    pressure(2) = 0.9e5;
    humidity(1) = 0.001;
elseif k == 22
    params = {'area_throat','2.2e-4'};
elseif k == 23
    params = {'area_ratio_nozzle','1.4'};
elseif k == 24
    params = {'area_ratio_mixing','5'};
elseif k <= 28
    losses = {'loss_primary','loss_secondary','loss_expansion','loss_mixing'};
    params = {losses{k-24},'0.73'};
    pressure(1) = 1.5e6;
elseif k == 29
    T = [375 325 330];
    humidity = [0.011 0.004 0.025];
elseif k == 30
    area = [0.003 0.002 0.008];
elseif k == 31
    pressure = [5 1.21 1.15]*1e5;
    T = [315 320 302];
    humidity = [0 0 0];
elseif k == 32
    pressure = [6 1 1]*1e5;
    T = 320*ones(1,3);
    humidity = [0.004 0.004 0.004];
end
params = [params,{'area_A',num(area(1)),'area_B',num(area(2)),'area_S',num(area(3))}];
suffix = [' (' domain ')'];
flow = [L 'Sensors/Flow Rate Sensor' suffix];
measurement = {};
sensor = [L 'Sensors/Pressure & Temperature Sensor' suffix];
temperatures = {'pressure','false','temperature','true'};
fixed = {'pressure_spec','foundation.enum.pressure_spec.specified'};
order = {[1 2],[3 4],[5 6]};
units = {'kg/s','W','kg/s','W','kg/s','W','K','K','K'};
header = 't_s,m_A_kg_s,phi_A_W,m_B_kg_s,phi_B_W,m_S_kg_s,phi_S_W,T_A_K,T_B_K,T_S_K';
if ma
    fixed = [fixed,{'temperature_spec','foundation.enum.temperature_spec.specified', ...
        'humidity_spec','foundation.enum.HumiditySpec.SpecificHumidity'}];
    measurement = {'energy_flow_measure','true','vapor_flow_measure','true'};
    order = {[10 1 2],[11 3 4],[12 5 6]};
    units = [units,{'kg/s','kg/s','kg/s'}];
    header = [header ',vapor_A_kg_s,vapor_B_kg_s,vapor_S_kg_s'];
end
reservoir = cell(1,3);
for j = 1:3
    reservoir{j} = [fixed,{'reservoir_pressure',num(pressure(j)),'reservoir_pressure_unit','Pa', ...
        'area_A',num(area(j)),'reservoir_temperature',num(T(j)),'reservoir_temperature_unit','K'}];
    if ma
        reservoir{j} = [reservoir{j},{'reservoir_x_w',num(humidity(j))}];
    end
end
blocks = {
    {[L 'Elements/Reservoir' suffix],reservoir{1},{'n0'},{'L1'},{},[]}
    {[L 'Elements/Reservoir' suffix],reservoir{2},{'sink'},{'L1'},{},[]}
    {[L 'Elements/Reservoir' suffix],reservoir{3},{'sec'},{'L1'},{},[]}
    {flow,measurement,{'n0','a'},{'L1','R1'},{},order{1}}
    {flow,measurement,{'sink','b'},{'L1','R1'},{},order{2}}
    {flow,measurement,{'sec','s'},{'L1','R1'},{},order{3}}
    {sensor,temperatures,{'a'},{'L1'},{},7}
    {sensor,temperatures,{'b'},{'L1'},{},8}
    {sensor,temperatures,{'s'},{'L1'},{},9}
    {[F 'Ejector' suffix],params,{'a','b','s'},{'L1','R1','R2'},{},[]}
    };
if ma
    table = moist_air_basic_models('P0');
    blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
end
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'Solver','ode14x','FixedStep','0.01','OutputOption','RefineOutputTimes','Refine','1');
out = sim(model,'TimeOut',45);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
assert(all(data(:,2)>0 & data(:,4)<0 & data(:,6)>0),'Ejector must entrain both inlet streams.');
fprintf('%s %d A=%.12g S=%.12g T=%.12g\n',domain,k,data(1,2),data(1,6),data(1,9));
file = sprintf('simscape_lib_fluid_systems_ejectors_%s_%02d.csv',domain,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
