function simscape_lib_fluid_systems_pd_compressors(output_folder, cases, fluids)
% 506b 기체·습공기·2상 유체 용적식 압축기의 압력비와 회전 속도에 따른 유량, 온도, 토크.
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
        simulate_displacement(output_folder,entry{1},k);
    end
end
end

function simulate_displacement(folder,domain,k)
[~,tag] = fileparts(tempname);
model = ['nuri506b_' tag];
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
ratios = [2 1 1.05 1.15 1.5 2.5 3 4 5 6 8 12 0.95 0.8 0.5];
base = 101325;
ratio = 2;
if k <= numel(ratios)
    ratio = ratios(k);
end
omega = 225;
T = [312 310];
humidity = [0.009 0.007];
if tp
    T = [480 520];
    prefix = 'fluids.two_phase_fluid.fluid_machines.enum.';
elseif ma
    prefix = 'fluids.moist_air.turbomachinery.enum.';
    if (k >= 10 && k <= 12) || k == 43 || k == 47
        humidity(2) = 0.002;
    end
    if k == 47
        T(1) = 285;
        humidity(1) = 0.003;
    end
else
    prefix = 'fluids.gas.turbomachinery.enum.';
end
params = {};
area = [0.01 0.01];
if k >= 16 && k <= 24
    speeds = [400 20 1 0.1 0 -0.1 -1 -50 -200];
    omega = speeds(k-15);
elseif k == 25
    params = {'v_disp','240','eta_vol_nom','0.81','pr_nom','3.4','n','1.41','mechanical_efficiency','0.73'};
    ratio = 2.1;
    area = [0.00045 0.0008];
elseif k == 26
    params = {'n','1.01','v_disp','70'};
    ratio = 3;
elseif k == 27
    base = 152000;
    ratio = 1.7;
    humidity = [0.016 0.004];
    T = T + [35 21];
elseif k == 28 || k == 29
    params = {'dispSpec',[prefix 'DisplacementSpecification.FlowSpeed'],'mdot_nom','0.006','omega_nom','2150'};
    if k == 29
        ratio = 4;
        T = T + [40 0];
        if ma
            params = [params,{'p_in_nominal','0.16','T_in_nominal','350','RH_in_nominal','0.37'}];
        else
            params = [params,{'p_in_nom','0.16','T_in_nom',num(T(1))}];
        end
    end
elseif k >= 30 && k <= 39
    params = {'thermodynamicModelSpec',[prefix 'ThermodynamicModel.Isentropic']};
    pressures = [1.1 1.25 1.5 1.9 2 3 4 5 0.7 2.15];
    ratio = pressures(k-29);
    if k == 39
        params = [params,{'v_disp','190','eta_vol_nom','0.87','eta_isen','0.81','pr_nom','3.2'}];
        area = [0.0004 0.00028];
    end
elseif k >= 40 && k <= 47
    params = {'efficiencySpec',[prefix 'VolumetricEfficiencyParameterization.Tabulated'], ...
        'pr_TLU','[1.25 2 3.5 5]','omega_TLU','[500 1400 2000 3200]', ...
        'eta_vol_TLU','[.94 .92 .91 .86;.90 .87 .86 .82;.86 .84 .81 .77;.76 .73 .71 .66]', ...
        'eta_isen_TLU','[.91 .89 .88 .82;.84 .8 .78 .75;.76 .74 .71 .67;.68 .65 .63 .60]'};
    speeds = [400 1600 2000 4150]*pi/30;
    pressures = [1.15 2.5 3.5 5.7];
    j = mod(k-40,4)+1;
    ratio = pressures(j);
    omega = speeds(j);
    if k >= 44
        params = [params,{'thermodynamicModelSpec',[prefix 'ThermodynamicModel.Isentropic']}];
    end
end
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
    {[F 'Positive-Displacement Compressor' suffix],params,{'a','b','r','gr'},{'L1','R1','R2','L2'},{},[]}
    };
if ma
    table = moist_air_basic_models('P0');
    blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
elseif tp
    table = two_phase_basic_models('P1');
    blocks{end+1} = {[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
end
if k == 48
    add_block([PS 'PS Sine Wave'],[model '/speed'],'bias','225','amplitude','180','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/speed'],'constant',num(omega),'constant_unit','rad/s');
end
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MinStepSizeMsg','error','Solver','ode23t');
out = sim(model,'TimeOut',45);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
fprintf('%s %d m=%.12g T=%.12g torque=%.12g\n',domain,k,data(1,2),data(1,8),data(1,6));
file = sprintf('simscape_lib_fluid_systems_pd_compressors_%s_%02d.csv',domain,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
