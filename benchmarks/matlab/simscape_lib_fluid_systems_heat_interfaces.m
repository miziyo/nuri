function simscape_lib_fluid_systems_heat_interfaces(output_folder,cases,fluids)
% 507b 열교환기 한 유로의 양단 질량·에너지, 열 포트 및 물리 신호를 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:64;
end
if nargin < 3
    fluids = {'G','TL'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k = cases
    for entry = fluids
        simulate_interface(output_folder,entry{1},k);
    end
end
end

function simulate_interface(folder,domain,k)
[~,tag] = fileparts(tempname);
model = ['nuri507b_' tag];
cleanup = onCleanup(@() close_system(model,0));
new_system(model);
tl = strcmp(domain,'TL');
num = @(x) sprintf('%.17g',x);
family = 'Gas/';
measurement = {};
area_key = 'area_A';
if tl
    family = 'Thermal Liquid/';
    measurement = {'energy_flow_measure','true'};
    area_key = 'area';
end
L = ['fl_lib/' family];
F = 'SimscapeFluids_lib/Heat Exchangers/Fundamental Components/';
suffix = [' (' domain ')'];
flow = [L 'Sensors/Flow Rate Sensor' suffix];
pressure = [201000 200000];
T = [325 305];
area = 0.01;
q = 300;
params = {'dynamic_compressibility','false'};
specific = any(k==[5:8 25:34 41:44 57:62]);
if specific
    pressure(1) = 209000;
    name = 'Specific Dissipation Heat Exchanger Interface';
    signals = {'J/(kg*K)','kg/s'};
    columns = 'Cp_J_kgK,m_kg_s';
else
    name = 'Heat Exchanger Interface';
    signals = {'W/K','W/(m^2*K)'};
    columns = 'C_W_K,h_W_m2K';
end
loss_enum = 'fluids.heat_exchangers.enum.PressureLossSpec.';
heat_enum = 'fluids.heat_exchangers.enum.HeatCoeffSpec.';
if any(k==[1 5])
    % 기본 운전점이다.
elseif any(k==[2 6])
    pressure = fliplr(pressure);
elseif any(k==[3 7])
    q = -200;
elseif any(k==[4 8])
    q = 0;
    T(:) = 293.15;
elseif k == 9
    params = [params,{'heat_transfer_spec',[heat_enum 'Gneilinski']}];
elseif k <= 15
    option = {'Haaland','TabulatedDarcy','TabulatedEuler'};
    params = [params,{'pressure_loss_spec',[loss_enum option{mod(k-10,3)+1}]}];
    if k>=13
        pressure = [200000 200300];
        params = [params,{'heat_transfer_spec',[heat_enum 'Gneilinski']}];
    end
elseif k <= 19
    option = {'TabulatedColburn','TabulatedNusselt'};
    params = [params,{'heat_transfer_spec',[heat_enum option{mod(k-16,2)+1}]}];
    if k>=18
        pressure = [200000 200100];
        params = [params,{'length_heat','0.7','heat_transfer_area','0.6'}];
    end
elseif k <= 24
    if k == 20
        params = [params,{'pressure_loss_coeff','3.4','heat_coeff','517'}];
    elseif k == 21
        area = 0.004;
        params = [params,{'min_flow_area',num(area),'Dh_press','0.05'}];
    elseif k == 22
        params = [params,{'T_nominal','311','p_nominal','0.19'}];
    elseif k == 23
        pressure(1) = 200000;
        T(:) = 293.15;
    elseif k == 24
        pressure(1) = 200000;
    end
elseif k <= 34
    if k <= 30
        drop = [3000 6000 12000 14000 18000 21000];
        pressure(1) = 2e5 + drop(k-24);
    elseif k == 31
        params = [params,{'T_ref_in','318','p_ref_in','0.17'}];
    elseif k == 32
        params = [params,{'mdot_dp_TLU','[0.01 0.25 0.45 2 5]', ...
            'p_diff_TLU','[100 8000 13000 44000 100000]','p_diff_TLU_unit','Pa'}];
    elseif k == 33
        pressure(1) = 200000;
        T(:) = 293.15;
    else
        pressure(1) = 200000;
    end
elseif k>=45 && k<=52
    drop = [2 8 25 60 90 130 240 350];
    pressure(1) = 2e5 + drop(k-44);
    coeff = 500;
    if tl
        coeff = 100;
    end
    params = [params,{'pressure_loss_coeff',num(coeff),'heat_transfer_spec',[heat_enum 'Gneilinski']}];
    q = 12;
elseif k>=53 && k<=56
    T = [301 309];
    pressure = [2e5 2.005e5];
    params = [params,{'heat_transfer_area','0.55','length_heat','1.25'}];
    if k==53
        params = [params,{'heat_transfer_spec',[heat_enum 'Gneilinski']}];
    elseif k==54
        params = [params,{'heat_transfer_spec',[heat_enum 'Gneilinski'], ...
            'pressure_loss_spec',[loss_enum 'Haaland'],'roughness','0.0001','length_press','2','Dh_press','0.08'}];
    elseif k==55
        params = [params,{'heat_transfer_spec',[heat_enum 'TabulatedColburn'], ...
            'Re_Colburn_TLU','[100 100000 2000000]','Colburn_factor_TLU','[0.02 0.01 0.002]'}];
    else
        params = [params,{'heat_transfer_spec',[heat_enum 'TabulatedNusselt'], ...
            'Re_Nu_TLU','[100 100000 2000000]','Pr_Nu_TLU','[0.5 8]','Nu_TLU','[1 10; 250 375; 1500 2100]'}];
    end
elseif k>=57 && k<=62
    drop = [80 200 1500 2400 7400 15000];
    pressure(1) = 2e5 + drop(k-56);
    params = [params,{'mdot_threshold','0.05'}];
elseif k>=63
    if k==63
        params = [params,{'pressure_loss_spec',[loss_enum 'TabulatedDarcy'], ...
            'Re_friction_TLU','[50 100000 2000000]','friction_factor_TLU','[0.3 0.07 0.03]'}];
    else
        params = [params,{'pressure_loss_spec',[loss_enum 'TabulatedEuler'], ...
            'Re_Euler_TLU','[50 100000 2000000]','Euler_TLU','[1.1 0.8 0.2]'}];
    end
else
    pressure_init = mean(pressure);
    if any(k==[36 42])
        pressure = fliplr(pressure);
    elseif any(k==[37 43])
        pressure_init = 0.25*pressure(1) + 0.75*pressure(2);
    elseif any(k==[38 44])
        pressure_init = 0.75*pressure(1) + 0.25*pressure(2);
        T = [307 322];
    elseif k==39
        params = [params,{'heat_transfer_spec',[heat_enum 'Gneilinski']}];
    elseif k==40
        params = [params,{'pressure_loss_spec',[loss_enum 'Haaland']}];
    end
    params{2} = 'true';
    key = 'p_init';
    if tl
        key = 'p0';
    end
    params = [params,{key,num(pressure_init),[key '_unit'],'Pa'}];
end
fixed = {'pressure_spec','foundation.enum.pressure_spec.specified'};
reservoir = @(j) [fixed,{'reservoir_pressure',num(pressure(j)),'reservoir_pressure_unit','Pa', ...
    area_key,num(area),'reservoir_temperature',num(T(j)),'reservoir_temperature_unit','K'}];
temperature = {'temperature_measure','foundation.enum.MeasurementReference.absolute'};
units = [{'kg/s','W','kg/s','W'},signals,{'K','K','K'}];
header = ['t_s,m_A_kg_s,phi_A_W,m_B_kg_s,phi_B_W,' columns ',T_H_K,T_A_K,T_B_K'];
sensor = [L 'Sensors/Pressure & Temperature Sensor' suffix];
temperatures = {'pressure','false','temperature','true'};
blocks = {
    {[L 'Elements/Reservoir' suffix],reservoir(1),{'n0'},{'L1'},{},[]}
    {[L 'Elements/Reservoir' suffix],reservoir(2),{'sink'},{'L1'},{},[]}
    {flow,measurement,{'n0','a'},{'L1','R1'},{},[1 2]}
    {flow,measurement,{'sink','b'},{'L1','R1'},{},[3 4]}
    {[F name suffix],params,{'a','b','h'},{'L1','L2','R1'},{},[5 6]}
    {'fl_lib/Thermal/Thermal Sources/Heat Flow Rate Source',{'heat_flow',num(q),'heat_flow_unit','W'},{'h','ref'},{'L1','R1'},{},[]}
    {'fl_lib/Thermal/Thermal Elements/Thermal Reference',{},{'ref'},{'L1'},{},[]}
    {'fl_lib/Thermal/Thermal Sensors/Temperature Sensor',temperature,{'h'},{'L1'},{},7}
    {sensor,temperatures,{'a'},{'L1'},{},8}
    {sensor,temperatures,{'b'},{'L1'},{},9}
    };
if tl
    blocks{end+1} = {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]};
end
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
set_param(model,'MaxStep','0.0001','StopTime','0.02','OutputTimes','linspace(0,0.02,101)');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
fprintf('%s %d A=%.12g T=%.12g Tf=%.12g\n',domain,k,data(1,2),data(1,8),data(end,8));
file = sprintf('simscape_lib_fluid_systems_heat_interfaces_%s_%02d.csv',domain,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
