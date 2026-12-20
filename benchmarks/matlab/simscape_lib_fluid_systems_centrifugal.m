function simscape_lib_fluid_systems_centrifugal(output_folder, cases, fluids)
% 503d 원심 펌프. 입력은 질량 유량과 축 각속도, 출력은 토크, 압력과 열액체 수지다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:13;
end
if nargin < 3
    fluids = {'IL','TL'};
end
for k = cases
    for entry = fluids
        domain = entry{1};
        [model,header] = pump_circuit(domain,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',30);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_centrifugal_%s_%02d.csv',domain,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: m=%.12g, torque=%.12g, p_B=%.12g\n',domain,k,data(1,2),data(1,end),data(1,end-2+strcmp(domain,'IL')));
        clear closer cleanup
    end
end
end

function [model,header] = pump_circuit(domain,k)
num = @(value) num2str(value,17);
tl = strcmp(domain,'TL');
if tl
    fluid = 'Thermal Liquid/';
    ports = {'L1','L2','R1','R2'};
    reverse = 'fluids.thermal_liquid.pumps_motors.enum.CentrifugalPumpMechOrientation.Negative';
else
    fluid = 'Isothermal Liquid/';
    ports = {'R3','L1','R1','R2'};
    reverse = 'fluids.isothermal_liquid.pumps_motors.enum.centrifugal_pump_mech_orientation.negative';
end
F = ['SimscapeFluids_lib/' fluid 'Pumps & Motors/'];
L = ['fl_lib/' fluid];
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
model = sprintf('nuri503d_%s_%d_%d',domain,k,randi(1e9));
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
if k == 10
    add_block([PS 'PS Sine Wave'],[model '/flow'],'bias','0.73','amplitude','0.65','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
elseif k < 12
    add_block([PS 'PS Constant'],[model '/flow'],'constant',num(flow),'constant_unit','kg/s');
end
fixed = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(p),'reservoir_pressure_unit','Pa'};
if tl
    fixed = [fixed,{'area',area,'reservoir_temperature',num(T),'reservoir_temperature_unit','K'}];
    params = [params,{'area',area}];
    blocks = {
        {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]}
        {[L 'Elements/Reservoir (TL)'],fixed,{'n0'},{'L1'},{},[]}
        {[L 'Elements/Reservoir (TL)'],fixed,{'sink'},{'L1'},{},[]}
        {[L 'Sensors/Flow Rate Sensor (TL)'],{'energy_flow_measure','true'},{'n0','a'},{'L1','R1'},{},[1 2]}
        {[L 'Sensors/Flow Rate Sensor (TL)'],{'energy_flow_measure','true'},{'out','b'},{'L1','R1'},{},[3 4]}
        {[L 'Sources/Flow Rate Source (TL)'],{'area',area},{'out','sink'},{'L1','R1'},{'flow'},[]}
        {[L 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'},{'b'},{'L1'},{},[5 6]}
        };
    header = 't_s,mdot_A_kg_s,Phi_A_W,mdot_B_kg_s,Phi_B_W,p_B_Pa,T_B_K,torque_N_m';
else
    oil = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
    absolute = {'pressure_measure','foundation.enum.pressure_measure.absolute'};
    blocks = {
        {[L 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]}
        {[L 'Elements/Reservoir (IL)'],fixed,{'n0'},{'L1'},{},[]}
        {[L 'Sensors/Flow Rate Sensor (IL)'],{},{'n0','a'},{'L1','R1'},{},1}
        {[L 'Sources/Flow Rate Source (IL)'],{},{'b','n0'},{'L1','R1'},{'flow'},[]}
        {[L 'Sensors/Pressure Sensor (IL)'],absolute,{'b'},{'L1'},{},2}
        };
    header = 't_s,mdot_A_kg_s,p_B_Pa,torque_N_m';
end
if k >= 12
    % 저항과 펌프가 만나는 운전점을 스스로 구한다.
    loss = {'delta_p_nominal','300000','delta_p_nominal_unit','Pa','mdot_nominal','0.6','laminar_fraction','0.001'};
    if tl
        blocks{6} = {[L 'Elements/Flow Resistance (TL)'],[loss,{'area',area}],{'out','sink'},{'L1','R1'},{},[]};
    else
        blocks{4} = {[L 'Elements/Flow Resistance (IL)'],loss,{'b','n0'},{'L1','R1'},{},[]};
    end
end
blocks = [blocks; {
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'speed'},[]}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},numel(split(header,','))-1}
    {[F 'Centrifugal Pump (' domain ')'],params,{'a','b','r','gr'},ports,{},[]}
    }];
nuri_lib_fluid_systems_wire(model,blocks);
end
