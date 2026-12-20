function simscape_lib_fluid_systems_compressors(output_folder, cases, fluids)
% 506c 기체·습공기·2상 유체 압축기의 압력비와 회전 속도에 따른 유량, 온도, 토크.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:48;
end
if nargin < 3
    fluids = {'G','MA','2P'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    for entry = fluids
        simulate_map(output_folder,entry{1},k);
    end
end
end

function simulate_map(folder,domain,k)
[~,tag] = fileparts(tempname);
model = ['nuri506c_' tag];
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
base = 101325;
area = [1 1];
T = [294 330];
humidity = [0.004 0.002];
reference = 288.15;
design_flow = 33;
design_rpm = 10000;
if tp
    prefix = 'fluids.two_phase_fluid.fluid_machines.enum.';
    reference = 373.15;
    T = [460 520];
    area = [0.01 0.01];
    design_flow = 0.2;
    design_rpm = 25000;
elseif ma
    prefix = 'fluids.moist_air.turbomachinery.enum.';
else
    prefix = 'fluids.gas.turbomachinery.enum.';
end
params = {'piDes','3','piMaxEff','2.7','mdotMaxEff',num(0.9*design_flow)};
r = [1 0.02 0.10 0.25 0.4 0.5 0.65 0.75 0.83 0.9 0.95 1.02 1.05 1.08 1.1 1.13 1.15 1.18];
ratio = 3;
speed = 1;
if k <= 18
    ratio = 1 + 2*r(k);
elseif k <= 26
    speeds = [0.5 0.65 0.75 0.8 0.85 0.9 0.95 1.025];
    speed = speeds(k-18);
    ratio = 1 + 2*speed^(1.5*5);
elseif k <= 32
    params = [params,{'efficiencyType',[prefix 'EfficiencyType.Constant'],'efficiencyValue','0.75'}];
    ratio = [1 1.25 2 2.4 3 3.25];
    ratio = ratio(k-26);
elseif k == 33
    params = [params,{'a','1.4','b','3','k','0.05','c','2.5','d','3.4','cCap','6','dCap','.8', ...
        'etaMax','0.93','etaMin','0.61','mechanical_efficiency','0.72'}];
    ratio = 2.25;
    speed = 0.91;
elseif k == 34
    params = [params,{'NDes',num(design_rpm*0.75),'p_reference','0.15','T_reference','335'}];
    speed = 0.75*sqrt(reference/335);
    base = 155000;
    area = area .* [0.7 1.8];
    ratio = 2.7;
elseif k == 35
    area = area .* [2 0.42];
    T = T + [25 35];
    humidity = [0.013 0.008];
    speed = 0.92;
    ratio = 2;
    if ma
        params = [params,{'RH_reference','0.55'}];
    end
elseif k >= 36 && k <= 48
    params = {'parameterization',[prefix 'CompressorParameterization.Tabulated'], ...
        'omega_TLU',mat2str([0.65 0.85 1 1.15]*design_rpm,17),'beta_TLU','[0 .2 .65 1]', ...
        'pr_TLU','[1.05 1.15 1.27 1.38;1.28 1.43 1.68 1.9;1.6 1.9 2.35 2.7;2.08 2.4 2.8 3.2]', ...
        'mdot_TLU',mat2str([.62 .6 .57 .5;.9 .87 .8 .69;1 .96 .89 .75;1.12 1.08 .97 .82]*design_flow,17), ...
        'eta_TLU','[.71 .75 .78 .7;.76 .81 .86 .78;.8 .84 .89 .79;.75 .8 .84 .78]'};
    speeds = [0.65 0.75 0.85 0.9 0.95 1 1 1 1.1 1.10 1 0.85 1];
    ratios = [1.18 1.46 1.5 1.88 2 1.7 1.9 2.29 2.38 2.55 1.2 1.25 1.7];
    speed = speeds(k-35);
    ratio = ratios(k-35);
    if ma && k == 36
        speed = 0.68;
    end
end
omega = speed*design_rpm*pi/30*sqrt(T(1)/reference);
pressure = [base base*ratio];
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
    {[F 'Compressor' suffix],params,{'a','b','r','gr'},{'L1','R1','R2','L2'},{},[]}
    };
if k >= 36 && k <= 48
    units{end+1} = '1';
    header = [header ',surge_margin'];
    blocks{end}{6} = numel(units);
end
if ma
    table = moist_air_basic_models('P0');
    blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
elseif tp
    table = two_phase_basic_models('P1');
    blocks{end+1} = {[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
end
if k == 48
    add_block([PS 'PS Sine Wave'],[model '/speed'],'bias',num(omega),'amplitude',num(omega*0.03),'phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/speed'],'constant',num(omega),'constant_unit','rad/s');
end
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','Solver','ode23t');
% 일부 조건에서 정지 상태로부터의 초기화가 음의 유량 해로 가는 것을 피한다.
if (ma && ismember(k,[3:6 13 18 21:23 27 29:31 34 35 45 48])) || ...
        (~ma && ~tp && ismember(k,[6 11 31 37 44]))
    % 전진 운전점의 초기 추정. 낮은 우선순위만 주고 정상해는 같은 회로의 방정식으로 정한다.
    hint = simscape.op.OperatingPoint;
    hint = set(hint,'b10/mdot_A',simscape.op.Target(design_flow*speed^5,'kg/s','Low'));
    hint = set(hint,'b10/mdot_B',simscape.op.Target(-design_flow*speed^5,'kg/s','Low'));
    hint = set(hint,'b10/A/p',simscape.op.Target(pressure(1),'Pa','Low'));
    hint = set(hint,'b10/B/p',simscape.op.Target(pressure(2),'Pa','Low'));
    if ~tp
        hint = set(hint,'b10/A/T',simscape.op.Target(T(1),'K','Low'));
        hint = set(hint,'b10/B/T',simscape.op.Target(T(1)*ratio^0.32,'K','Low'));
    end
    ws = get_param(model,'ModelWorkspace');
    assignin(ws,'initial_conditions',hint);
    set_param(model,'SimscapeUseOperatingPoints','on','SimscapeOperatingPoint','initial_conditions');
end
out = sim(model,'TimeOut',45);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
assert(all(data(:,2) > 0),'A forward compressor test must not reverse flow.');
fprintf('%s %d m=%.12g T=%.12g torque=%.12g\n',domain,k,data(1,2),data(1,8),data(1,6));
file = sprintf('simscape_lib_fluid_systems_compressors_%s_%02d.csv',domain,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
