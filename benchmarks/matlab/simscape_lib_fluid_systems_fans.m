function simscape_lib_fluid_systems_fans(output_folder, cases, fluids)
% 503h 기체와 습공기의 팬. 질량 유량과 축 속도를 주고 공기 상태와 축 토크를 대조한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:18;
end
if nargin < 3
    fluids = {'G','MA'};
end
for k = cases
    for entry = fluids
        domain = entry{1};
        [model,header] = fan_circuit(domain,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',45);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_fans_%s_%02d.csv',domain,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: m=%.10g, p_B=%.12g, torque=%.10g\n',domain,k,data(1,2),data(1,6),data(1,9));
        clear closer cleanup
    end
end
end

function [model,header] = fan_circuit(domain,k)
num = @(value) num2str(value,17);
ma = strcmp(domain,'MA');
if ma
    family = 'Moist Air/';
    options = 'fluids.moist_air.turbomachinery.enum.';
else
    family = 'Gas/';
    options = 'fluids.gas.turbomachinery.enum.';
end
L = ['fl_lib/' family];
F = ['SimscapeFluids_lib/' family 'Turbomachinery/'];
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
model = sprintf('nuri503h_%s_%d_%d',domain,k,randi(1e9));
new_system(model);
p = 120000;
T = [303,303];
area = [0.01,0.01];
humidity = [0.01,0.01];
omega = 100*pi;
mass = 0.12;
params = {};
if k == 2
    mass = 0;
elseif k == 3
    mass = 0.22;
elseif k == 4
    mass = 0.36;
elseif k == 5
    mass = -0.05;
    T = [321,310];
    humidity = [0.014,0.006];
elseif k == 6
    mass = 0;
    omega = 0;
elseif k == 7
    mass = 0.008;
    omega = -100;
elseif k == 8
    mass = 0.102;
    omega = 233;
    area = [0.004,0.007];
    p = 170000;
    T = [342,331];
    humidity = [0.024,0.014];
    params = {'diameter_ratio','1.08','flow_rate_nominal','0.15','pressure_nominal','3900', ...
        'eta_nominal','0.61','pressure_max','5700','flow_rate_max','0.31','omega_ref_nominal','2450'};
elseif k == 9
    omega = -320;
    params = {'mech_orientation',[options 'FanMechanicalOrientation.Negative'],'diameter_ratio','0.9'};
elseif k == 10
    omega = 325;
elseif k == 11
    mass = 0.12;
    p = 240000;
    T = [341,323];
elseif k == 12
    mass = 0.002;
    omega = 3.14;
elseif k == 15
    mass = 0.185;
    omega = 340;
    params = {'mechanical_power_spec',[options 'FanMechanicalPowerSpec.Power'],'power_nominal','2250'};
elseif k == 16
    T = [328,300];
    humidity = [0.015,0.006];
elseif k == 17
    T = [313,331];
    humidity = [0.006,0.016];
    mass = -1e-6;
end
if k == 18
    add_block([PS 'PS Sine Wave'],[model '/speed'],'bias','0','amplitude','325','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
elseif k == 14
    add_block([PS 'PS Sine Wave'],[model '/speed'],'bias','300','amplitude','30','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/speed'],'constant',num(omega),'constant_unit','rad/s');
end
if k == 16
    add_block([PS 'PS Sine Wave'],[model '/flow'],'bias','0','amplitude','0.08','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
elseif k == 10
    add_block([PS 'PS Sine Wave'],[model '/flow'],'bias','0.155','amplitude','0.14','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
elseif k ~= 13 && k ~= 14
    add_block([PS 'PS Constant'],[model '/flow'],'constant',num(mass),'constant_unit','kg/s');
end
params = [params,{'area_A',num(area(1)),'area_B',num(area(2))}];
fixed = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(p),'reservoir_pressure_unit','Pa'};
measurement = {};
if ma
    fixed = [fixed,{'temperature_spec','foundation.enum.temperature_spec.specified', ...
        'humidity_spec','foundation.enum.HumiditySpec.SpecificHumidity'}];
    measurement = {'energy_flow_measure','true'};
end
reservoir = cell(1,2);
for j = 1:2
    reservoir{j} = [fixed,{'area_A',num(area(j)),'reservoir_temperature',num(T(j)),'reservoir_temperature_unit','K'}];
    if ma
        reservoir{j} = [reservoir{j},{'reservoir_x_w',num(humidity(j))}];
    end
end
suffix = [' (' domain ')'];
sensor = [L 'Sensors/Pressure & Temperature Sensor' suffix];
meter = [L 'Sensors/Flow Rate Sensor' suffix];
source = {'area_A',num(area(2)),'area_B',num(area(2)),'power_spec','foundation.enum.power_spec.none'};
blocks = {
    {[L 'Elements/Reservoir' suffix],reservoir{1},{'n0'},{'L1'},{},[]}
    {[L 'Elements/Reservoir' suffix],reservoir{2},{'sink'},{'L1'},{},[]}
    {meter,measurement,{'n0','a'},{'L1','R1'},{},[1 2]}
    {meter,measurement,{'out','b'},{'L1','R1'},{},[3 4]}
    {[L 'Sources/Flow Rate Source' suffix],source,{'out','sink'},{'L1','R1'},{'flow'},[]}
    {sensor,{'temperature','true'},{'b'},{'L1'},{},[5 6]}
    {sensor,{'pressure','false','temperature','true'},{'a'},{'L1'},{},7}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'speed'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},8}
    {[F 'Fan' suffix],params,{'a','b','r','gr'},{'L1','R1','R2','L2'},{},[]}
    };
if ma
    table = moist_air_basic_models('P0');
    blocks{end+1} = {[L 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
end
if k == 13 || k == 14
    loss = {'delta_p_nominal','5000','delta_p_nominal_unit','Pa','mdot_nominal','0.12','laminar_fraction','0.05','area',num(area(2))};
    blocks{5} = {[L 'Elements/Flow Resistance' suffix],loss,{'out','sink'},{'L1','R1'},{},[]};
end
header = 't_s,mdot_A_kg_s,Phi_A_W,mdot_B_kg_s,Phi_B_W,p_B_Pa,T_B_K,T_A_K,torque_N_m';
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y2_ps'],'Unit','W');
set_param([model '/y4_ps'],'Unit','W');
set_param([model '/y5_ps'],'Unit','Pa');
set_param(model,'Solver','ode23t','MinStepSizeMsg','error');
end
