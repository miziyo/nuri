function simscape_lib_fluid_systems_displacement_pumps_2p(output_folder, cases, models)
% 503g 2상 유체 고정·가변 용량 펌프의 유량, 동력, 축 토크와 두 포트의 온도.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:10;
end
if nargin < 3
    models = 1:2;
end
for k = cases
    for variant = models
        [model,name] = build_machine(variant,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',100);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,10]) && all(isfinite(data),'all'));
        path = fullfile(output_folder,sprintf('simscape_lib_fluid_systems_displacement_pumps_2p_%s_%02d.csv',name,k));
        fid = fopen(path,'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'t_s,mdot_A_kg_s,Phi_A_W,mdot_B_kg_s,Phi_B_W,torque_R_N_m,T_A_K,u_A_J_kg,T_B_K,u_B_J_kg\n');
        fprintf(fid,[repmat('%.17e,',1,9) '%.17e\n'],data');
        fprintf('%s %d: m=%g, Phi=%g, torque=%g, T=%g/%g\n',name,k,data(1,2),data(1,3)+data(1,5),data(1,[6 7 9]));
        clear closer cleanup
    end
end
end

function [model,name] = build_machine(variant,k)
variable = variant == 2;
num = @(value) num2str(value,17);
F = 'SimscapeFluids_lib/Two-Phase Fluid/Fluid Machines/';
TP = 'fl_lib/Two-Phase Fluid/';
ME = 'fl_lib/Mechanical/';
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
port = {'R3','L1'};
if variable
    type = 'Variable';
    port = {'R3','L2'};
    inputs = {'D'};
else
    type = 'Fixed';
    inputs = {};
end
name = [type 'Pump'];
model = sprintf('nuri503g_%s_%d_%d',name,k,randi(1e9));
new_system(model);
p = [3e6,7e6];
T = [295,338];
omega = 120;
D = 22;
params = {};
area = 0.01;
if k == 2
    omega = -90;
    D = -20;
elseif k == 3
    p = [6e6,1.3e6];
    omega = -125;
    T = [315,302];
    D = 50;
    params = {'no_load_torque','0.75','mu_nominal','1.25','vol_eff_nominal','0.87','mech_eff_nominal','0.81'};
elseif k == 4
    p = [5e6,5e6];
    omega = 0;
    D = 0;
elseif k == 5
    omega = 0.001;
    D = -12;
    params = {'no_load_torque','0.3'};
elseif k == 6
    omega = 0;
    D = 0;
elseif k == 7
    area = 0.0004;
    params = {'area',num(area),'omega_nominal','1300','p_nominal','7'};
    T = [351,311];
elseif k == 8
    p = [3e6,3.0004e6];
    T = [283,343];
    D = -25;
    omega = -0.003;
elseif k == 9
    p = [2.5e6,5.2e6];
    omega = 245;
    T = [335,316];
    D = 26;
    if variable
        params = {'displacement_nominal','36'};
    else
        params = {'displacement','36'};
    end
elseif k == 10
    p = [4e6,1.8e6];
    T = [332,321];
    D = -32;
    omega = 140;
end
table = two_phase_basic_models('P1');
reservoir = @(j) {'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false', ...
    'energy_spec','foundation.enum.ReservoirEnergySpec2P.Temperature','reservoir_pressure',num(p(j)), ...
    'reservoir_pressure_unit','Pa','reservoir_temperature',num(T(j)),'reservoir_temperature_unit','K','area_A',num(area)};
blocks = {
    {[TP 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]}
    {[TP 'Elements/Reservoir (2P)'],reservoir(1),{'n0'},{'L1'},{},[]}
    {[TP 'Elements/Reservoir (2P)'],reservoir(2),{'n1'},{'L1'},{},[]}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[TP 'Sensors/Flow Rate Sensor (2P)'],{'energy_flow_measure','true'},{'n0','a'},{'L1','R1'},{},[1 2]}
    {[TP 'Sensors/Flow Rate Sensor (2P)'],{'energy_flow_measure','true'},{'n1','b'},{'L1','R1'},{},[3 4]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'speed'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},5}
    {[TP 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'],{'pressure','false','temperature','true','internal_energy','true'},{'a'},{'L1'},{},[6 7]}
    {[TP 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'],{'pressure','false','temperature','true','internal_energy','true'},{'b'},{'L1'},{},[8 9]}
    {[F type '-Displacement Pump (2P)'],params,{'a','b','r','gr'},[port,{'R1','R2'}],inputs,[]}
    };
PS = 'fl_lib/Physical Signals/Sources/';
if k == 7 && ~variable
    add_block([PS 'PS Sine Wave'],[model '/speed'],'amplitude','115','frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','35');
else
    add_block([PS 'PS Constant'],[model '/speed'],'constant',num(omega),'constant_unit','rad/s');
end
if variable
    if k == 7
        add_block([PS 'PS Sine Wave'],[model '/D'],'amplitude','30','frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias','5');
    else
        add_block([PS 'PS Constant'],[model '/D'],'constant',num(D),'constant_unit','cm^3/rev');
    end
end
nuri_lib_fluid_systems_wire(model,blocks);
for i = [2 4]
    set_param(sprintf('%s/y%d_ps',model,i),'Unit','W');
end
for i = [7 9]
    set_param(sprintf('%s/y%d_ps',model,i),'Unit','J/kg');
end
set_param(model,'Solver','ode23t','MinStepSizeMsg','error');
end
