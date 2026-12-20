function simscape_lib_fluid_systems_centrifugal_2p(output_folder, cases)
% 503f 2상 유체 원심 펌프. 과냉 액체로 운전하는 물 회로에서 양정과 축 토크를 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:19;
end
for k = cases
    [model,header] = pump_circuit(k);
    cleanup = onCleanup(@() close_system(model,0));
    out = sim(model,'TimeOut',60);
    data = [out.tout(:),out.yout];
    assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
    file = sprintf('simscape_lib_fluid_systems_centrifugal_2p_%02d.csv',k);
    fid = fopen(fullfile(output_folder,file),'w');
    assert(fid >= 0);
    closer = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',header);
    fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
    fprintf(fid,fmt,data');
    fprintf('2P %d: m=%.12g, torque=%.12g, p_B=%.12g\n',k,data(1,2),data(1,end),data(1,6));
    clear closer cleanup
end
end

function [model,header] = pump_circuit(k)
num = @(value) num2str(value,17);
reverse = 'fluids.two_phase_fluid.fluid_machines.enum.CentrifugalPumpMechOrientation.Negative';
F = 'SimscapeFluids_lib/Two-Phase Fluid/Fluid Machines/';
L = 'fl_lib/Two-Phase Fluid/';
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
model = sprintf('nuri503f_%d_%d',k,randi(1e9));
new_system(model);
p = 3e6;
T = 314;
area = '0.01';
omega = 1770*pi/30;
flow = 0.4;
params = {};
if k == 2
    flow = 0;
elseif k == 3
    flow = 0.95;
elseif k == 4
    flow = 1.5;
elseif k == 5
    flow = -0.08;
elseif k == 6
    flow = 0;
    omega = 0;
elseif k == 7
    flow = 0.025;
    omega = -120;
elseif k == 8
    params = {'diameter_ratio','1.15','capacity_ref_nominal','52','capacity_ref_max','93', ...
        'head_ref_max','75','head_ref_nominal','54','power_ref_nominal','1.3','omega_ref_analytic','1520'};
    T = 349;
    area = '0.0005';
    flow = 0.97;
    omega = 165;
elseif k == 9
    omega = -195;
    params = {'mech_orientation',reverse,'diameter_ratio','0.88','omega_threshold_factor','0.02'};
elseif k == 10
    flow = 0.48;
    omega = 200;
elseif k == 11
    flow = 0.007;
    omega = 2.5;
end
if k == 13
    add_block([PS 'PS Sine Wave'],[model '/speed'],'bias','185','amplitude','22','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/speed'],'constant',num(omega),'constant_unit','rad/s');
end
if k >= 14
    bias = [0,0.0005,-0.0005,0.04,-0.04,0];
    amplitude = [0.02,0.00045,0.00045,0.039,0.039,0.02];
    if k == 19
        area = '0.002';
        T = 348;
    end
    add_block([PS 'PS Sine Wave'],[model '/flow'],'bias',num(bias(k-13)),'amplitude',num(amplitude(k-13)),'phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
elseif k == 10
    add_block([PS 'PS Sine Wave'],[model '/flow'],'bias','0.73','amplitude','0.65','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
elseif k < 12
    add_block([PS 'PS Constant'],[model '/flow'],'constant',num(flow),'constant_unit','kg/s');
end
table = two_phase_basic_models('P1');
fixed = {'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false', ...
    'reservoir_pressure',num(p),'reservoir_pressure_unit','Pa','area_A',area, ...
    'energy_spec','foundation.enum.ReservoirEnergySpec2P.Temperature','reservoir_temperature',num(T),'reservoir_temperature_unit','K'};
params = [params,{'area',area}];
sensor = [L 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'];
blocks = {
    {[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]}
    {[L 'Elements/Reservoir (2P)'],fixed,{'n0'},{'L1'},{},[]}
    {[L 'Elements/Reservoir (2P)'],fixed,{'sink'},{'L1'},{},[]}
    {[L 'Sensors/Flow Rate Sensor (2P)'],{},{'n0','a'},{'L1','R1'},{},[1 2]}
    {[L 'Sensors/Flow Rate Sensor (2P)'],{},{'out','b'},{'L1','R1'},{},[3 4]}
    {[L 'Sources/Flow Rate Source (2P)'],{'area_A',area,'area_B',area,'power_spec','foundation.enum.power_spec.none'},{'out','sink'},{'L1','R1'},{'flow'},[]}
    {sensor,{'temperature','true','internal_energy','true'},{'b'},{'L1'},{},[5 6 7]}
    {sensor,{'pressure','false','temperature','true','internal_energy','true'},{'a'},{'L1'},{},[8 9]}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'speed'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},10}
    {[F 'Centrifugal Pump (2P)'],params,{'a','b','r','gr'},{'R3','L1','R1','R2'},{},[]}
    };
if k == 12 || k == 13
    loss = {'delta_p_nominal','300000','delta_p_nominal_unit','Pa','mdot_nominal','0.6','laminar_fraction','0.001'};
    blocks{6} = {[L 'Elements/Flow Resistance (2P)'],[loss,{'area',area}],{'out','sink'},{'L1','R1'},{},[]};
end
header = 't_s,mdot_A_kg_s,Phi_A_W,mdot_B_kg_s,Phi_B_W,p_B_Pa,T_B_K,u_B_J_kg,T_A_K,u_A_J_kg,torque_N_m';
nuri_lib_fluid_systems_wire(model,blocks);
for i = [2 4]
    set_param(sprintf('%s/y%d_ps',model,i),'Unit','W');
end
set_param([model '/y5_ps'],'Unit','Pa');
for i = [7 9]
    set_param(sprintf('%s/y%d_ps',model,i),'Unit','J/kg');
end
set_param(model,'Solver','ode23t','MinStepSizeMsg','error');
end
