function simscape_lib_fluid_systems_turbines(output_folder, cases, fluids)
% 506a 기체·습공기·2상 유체 터빈의 압력비와 회전 속도에 따른 유량, 온도, 토크.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:53;
end
if nargin < 3
    fluids = {'G','MA','2P'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    for entry = fluids
        simulate_turbine(output_folder,entry{1},k);
    end
end
end

function simulate_turbine(folder,domain,k)
[~,tag] = fileparts(tempname);
model = ['nuri506a_' tag];
cleanup = onCleanup(@() close_system(model,0));
new_system(model);
ma = strcmp(domain,'MA');
tp = strcmp(domain,'2P');
num = @(x) sprintf('%.17g',x);
if ma
    family = 'Moist Air/';
elseif tp
    family = 'Two-Phase Fluid/';
else
    family = 'Gas/';
end
L = ['fl_lib/' family];
F = ['SimscapeFluids_lib/' family 'Turbomachinery/'];
if tp
    F = 'SimscapeFluids_lib/Two-Phase Fluid/Fluid Machines/';
end
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
ratios = [2 1.1 1.2 1.3 1.5 1.8 1.95 2.1 2.5 3 4 1.01 1.001 1.0001 1 0.99 0.8 0.5 1.4 2.8];
ratio = 2;
if k <= numel(ratios)
    ratio = ratios(k);
end
T = [540 460];
area = [1 1];
nominal = 48;
humidity = [0.008 0.008];
if tp
    area = [0.01 0.01];
    nominal = 0.48;
end
params = {};
omega = 1000;
base = 101325;
if k == 19 || k == 20
    params = {'pr_nom','3','mdot_nom',num(nominal/2),'efficiency_constant','0.68','mechanical_efficiency','0.82'};
elseif k == 21
    omega = 500;
elseif k == 22
    omega = 20;
elseif k == 23
    omega = 1;
elseif k == 24
    omega = 0.1;
elseif k == 25
    omega = -80;
elseif k == 26
    omega = 0;
elseif k == 27
    T = [430 400];
    humidity = [0.018 0.004];
    ratio = 1.7;
elseif k == 28
    base = 1.6e5;
    ratio = 1.6;
    T = [574 421];
    humidity = [0.004 0.012];
elseif k == 29
    params = {'mdot_nom',num(nominal/3),'p_reference','0.13','T_reference','355'};
    area = area .* [0.35 0.5];
elseif k == 30
    area = area .* [0.75 1.8];
    ratio = 1.4;
elseif k == 31
    area = area .* [1.8 0.75];
    ratio = 1.7;
elseif k == 32
    params = {'mechanical_efficiency','0.99','efficiency_constant','0.9'};
    ratio = 2.5;
elseif k >= 33 && k <= 48
    if ma
        mode = 'fluids.moist_air.turbomachinery.enum.TurbineParameterization.Tabulated1D';
    elseif tp
        mode = 'fluids.two_phase_fluid.fluid_machines.enum.TurbineParameterization.Tabulated1D';
    else
        mode = 'fluids.gas.turbomachinery.enum.TurbineParameterization.Tabulated1D';
    end
    maps = [1 1.02 1.1 1.25 1.3 1.4 1.55 1.75 2 2.15 2.3 2.4 2.7 4 0.8 0.97];
    ratio = maps(k-32);
    params = {'parameterization',mode,'pr_mdot_TLU','[1.25 1.5 1.8 2.1 2.3]', ...
        'mdot_TLU',mat2str([0.6 0.75 0.85 0.98 1]*nominal,17), ...
        'pr_eta_TLU','[1.1 1.3 1.55 1.75 2.1 2.4]','eta_TLU','[.52 .62 .75 .88 .9 .73]'};
elseif k >= 49 && k <= 52
    params = {'variable_nozzle','true','min_nozzle_opening','0.1','max_nozzle_opening','0.85'};
    openings = [0.04 0.55 0.95];
    if k == 52
        add_block([PS 'PS Sine Wave'],[model '/opening'],'bias','0.45','amplitude','0.49','phase','0', ...
            'frequency_SI','1','frequency_SI_unit','Hz');
    else
        add_block([PS 'PS Constant'],[model '/opening'],'constant',num(openings(k-48)),'constant_unit','1');
    end
end
pressure = [base*ratio base];
params = [params,{'area_A',num(area(1)),'area_B',num(area(2))}];
suffix = [' (' domain ')'];
flow = [L 'Sensors/Flow Rate Sensor' suffix];
measurement = {};
sensor = [L 'Sensors/Pressure & Temperature Sensor' suffix];
temperatures = {'pressure','false','temperature','true'};
fixed = {'pressure_spec','foundation.enum.pressure_spec.specified'};
orderA = [1 2];
orderB = [3 4];
units = {'kg/s','W','kg/s','W','N*m','K','K'};
header = 't_s,m_A_kg_s,phi_A_W,m_B_kg_s,phi_B_W,torque_N_m,T_A_K,T_B_K';
if ma
    fixed = [fixed,{'temperature_spec','foundation.enum.temperature_spec.specified', ...
        'humidity_spec','foundation.enum.HumiditySpec.SpecificHumidity'}];
    measurement = {'energy_flow_measure','true','vapor_flow_measure','true'};
    orderA = [8 1 2];
    orderB = [9 3 4];
    units = [units,{'kg/s','kg/s'}];
    header = [header ',vapor_A_kg_s,vapor_B_kg_s'];
elseif tp
    fixed = {'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false', ...
        'energy_spec','foundation.enum.ReservoirEnergySpec2P.Temperature'};
    sensor = [L 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'];
    measurement = {'energy_flow_measure','true'};
    temperatures = [temperatures,{'internal_energy','false'}];
end
reservoir = cell(1,2);
for j = 1:2
    reservoir{j} = [fixed,{'reservoir_pressure',num(pressure(j)),'reservoir_pressure_unit','Pa', ...
        'area_A',num(area(j)),'reservoir_temperature',num(T(j)),'reservoir_temperature_unit','K'}];
    if ma
        reservoir{j} = [reservoir{j},{'reservoir_x_w',num(humidity(j))}];
    end
end
blocks = {
    {[L 'Elements/Reservoir' suffix],reservoir{1},{'n0'},{'L1'},{},[]}
    {[L 'Elements/Reservoir' suffix],reservoir{2},{'sink'},{'L1'},{},[]}
    {flow,measurement,{'n0','a'},{'L1','R1'},{},orderA}
    {flow,measurement,{'sink','b'},{'L1','R1'},{},orderB}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'speed'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},5}
    {sensor,temperatures,{'a'},{'L1'},{},6}
    {sensor,temperatures,{'b'},{'L1'},{},7}
    {[F 'Turbine' suffix],params,{'a','b','r','gr'},{'L1','R1','L2','R2'},{},[]}
    };
if k >= 49 && k <= 52
    blocks{end}{5} = {'opening'};
end
if ma
    table = moist_air_basic_models('P0');
    blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
elseif tp
    table = two_phase_basic_models('P1');
    blocks{end+1} = {[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
end
if k == 53
    add_block([PS 'PS Sine Wave'],[model '/speed'],'bias','800','amplitude','530','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/speed'],'constant',num(omega),'constant_unit','rad/s');
end
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
% 일곱 정적 조건에서 ode15s의 초기화·최소 스텝 문제가 있어 ode23t로 재현한다.
set_param(model,'MinStepSizeMsg','error');
if k >= 33 || (~tp && ismember(k,[5 6 16 19 20])) || (k == 27 && ~tp && ~ma)
    set_param(model,'Solver','ode23t');
end
out = sim(model,'TimeOut',45);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
fprintf('%s %d m=%.12g T=%.12g torque=%.12g\n',domain,k,data(1,2),data(1,8),data(1,6));
file = sprintf('simscape_lib_fluid_systems_turbines_%s_%02d.csv',domain,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
