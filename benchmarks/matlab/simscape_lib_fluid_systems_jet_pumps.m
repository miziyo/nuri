function simscape_lib_fluid_systems_jet_pumps(output_folder, cases, fluids)
% 503e 제트 펌프. A, S 유량과 B 압력을 정하고 압력, 질량 유량과 열 수지를 구한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:18;
end
if nargin < 3
    fluids = {'IL','TL'};
end
for k = cases
    for entry = fluids
        domain = entry{1};
        [model,header] = jet_circuit(domain,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',30);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_jet_pumps_%s_%02d.csv',domain,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: p_A=%.12g, p_S=%.12g\n',domain,k,data(1,2),data(1,3));
        clear closer cleanup
    end
end
end

function [model,header] = jet_circuit(domain,k)
num = @(value) num2str(value,17);
tl = strcmp(domain,'TL');
if tl
    fluid = 'Thermal Liquid/';
else
    fluid = 'Isothermal Liquid/';
end
F = ['SimscapeFluids_lib/' fluid 'Pumps & Motors/'];
L = ['fl_lib/' fluid];
PS = 'fl_lib/Physical Signals/Sources/';
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
model = sprintf('nuri503e_%s_%d_%d',domain,k,randi(1e9));
new_system(model);
pressure = 3e6;
T = [314,314,314];
flow = [1.0,0.4];
params = {};
if k == 2
    flow = [1.7,1.2];
    T = [327,297,311];
elseif k == 3
    flow = [1,0];
elseif k == 4
    flow = [1.2,-0.4];
    T = [351,311,298];
elseif k == 5
    flow = [-0.3,1.5];
    T = [311,330,287];
elseif k == 6
    flow = [-1,-0.6];
    T = [311,335,304];
elseif k == 7
    flow = [0.4,0.12];
    params = {'nozzle_area','0.00006','area_ratio_nozzle_throat','0.35','area_ratio_diffuser','0.41', ...
        'loss_coeff_nozzle','0.15','loss_coeff_secondary','0.012','loss_coeff_throat','0.08','loss_coeff_diffuser','0.18'};
elseif k == 8
    flow = [1.4,0.5];
    params = {'p_nozzle_min','2999500','p_nozzle_min_unit','Pa'};
elseif k == 9
    flow = [0.002,0.003];
elseif k == 10
    T = [350,290,313];
elseif k == 11
    flow = [0,0];
elseif k == 12
    flow = [0.4,-0.9];
elseif k == 13
    flow = [-0.6,0.25];
elseif k == 14
    flow = [0,1.1];
    T = [295,328,314];
elseif k == 15
    flow = [0.44,-0.44];
    T = [325,302,296];
elseif k == 16
    flow = [0,0];
    T = [349,298,317];
elseif k >= 17
    T = [319,307,301];
end
if k == 10 || k == 18
    add_block([PS 'PS Sine Wave'],[model '/drive'],'bias','1.25','amplitude','0.75','phase','0', ...
        'frequency_SI','1','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/drive'],'constant',num(flow(1)),'constant_unit','kg/s');
end
if k < 17
    add_block([PS 'PS Constant'],[model '/draw'],'constant',num(flow(2)),'constant_unit','kg/s');
end
fixed = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(pressure),'reservoir_pressure_unit','Pa'};
if tl
    reservoir = @(j) [fixed,{'reservoir_temperature',num(T(j)),'reservoir_temperature_unit','K'}];
    energy = {'energy_flow_measure','true'};
    temperature = {'pressure','false','temperature','true'};
    sensor = [L 'Sensors/Pressure & Temperature Sensor (TL)'];
    blocks = {
        {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]}
        {[L 'Elements/Reservoir (TL)'],reservoir(1),{'n0'},{'L1'},{},[]}
        {[L 'Elements/Reservoir (TL)'],reservoir(2),{'n1'},{'L1'},{},[]}
        {[L 'Elements/Reservoir (TL)'],reservoir(3),{'n2'},{'L1'},{},[]}
        {[L 'Sources/Flow Rate Source (TL)'],{},{'n0','up'},{'L1','R1'},{'drive'},[]}
        {[L 'Sources/Flow Rate Source (TL)'],{},{'n1','side'},{'L1','R1'},{'draw'},[]}
        {sensor,{},{'a'},{'L1'},{},1}
        {sensor,{},{'s'},{'L1'},{},2}
        {[L 'Sensors/Flow Rate Sensor (TL)'],energy,{'up','a'},{'L1','R1'},{},[3 4]}
        {[L 'Sensors/Flow Rate Sensor (TL)'],energy,{'side','s'},{'L1','R1'},{},[5 6]}
        {[L 'Sensors/Flow Rate Sensor (TL)'],energy,{'n2','b'},{'L1','R1'},{},[7 8]}
        {sensor,temperature,{'a'},{'L1'},{},9}
        {sensor,temperature,{'s'},{'L1'},{},10}
        {sensor,temperature,{'b'},{'L1'},{},11}
        };
    header = 't_s,p_A_Pa,p_S_Pa,mdot_A_kg_s,Phi_A_W,mdot_S_kg_s,Phi_S_W,mdot_B_kg_s,Phi_B_W,T_A_K,T_S_K,T_B_K';
else
    oil = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
    absolute = {'pressure_measure','foundation.enum.pressure_measure.absolute'};
    blocks = {
        {[L 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]}
        {[L 'Elements/Reservoir (IL)'],fixed,{'n0'},{'L1'},{},[]}
        {[L 'Sources/Flow Rate Source (IL)'],{},{'n0','a'},{'L1','R1'},{'drive'},[]}
        {[L 'Sources/Flow Rate Source (IL)'],{},{'n0','s'},{'L1','R1'},{'draw'},[]}
        {[L 'Sensors/Pressure Sensor (IL)'],absolute,{'a'},{'L1'},{},1}
        {[L 'Sensors/Pressure Sensor (IL)'],absolute,{'s'},{'L1'},{},2}
        {[L 'Sensors/Flow Rate Sensor (IL)'],{},{'n0','b'},{'L1','R1'},{},3}
        };
    header = 't_s,p_A_Pa,p_S_Pa,mdot_B_kg_s';
end
if k >= 17
    % 흡입 유량은 저장조·저항·제트 펌프에서 결정한다.
    loss = {'delta_p_nominal','20000','delta_p_nominal_unit','Pa','mdot_nominal','0.4','laminar_fraction','0.001'};
    if tl
        blocks{6} = {[L 'Elements/Flow Resistance (TL)'],loss,{'n1','side'},{'L1','R1'},{},[]};
    else
        blocks{4} = {[L 'Elements/Flow Resistance (IL)'],loss,{'n0','s'},{'L1','R1'},{},[]};
    end
end
blocks{end+1} = {[F 'Jet Pump (' domain ')'],params,{'a','s','b'},{'L1','L2','R1'},{},[]};
nuri_lib_fluid_systems_wire(model,blocks);
end
