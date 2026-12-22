function simscape_lib_fluid_systems_cooling_tower(output_folder,cases)
% 509d 열액체와 습공기 냉각탑. 수조와 보충수를 포함하고 외기 상태를 신호로 준다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:66;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    cooling_tower(output_folder,k);
end
end

function cooling_tower(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri509d_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
machine = 'SimscapeFluids_lib/Heat Exchangers/Thermal Liquid - Moist Air/Cooling Tower (TL-MA)';
E = 'fluids.heat_exchangers.enum.';
L = 'fl_lib/Thermal Liquid/';
PS = 'fl_lib/Physical Signals/Sources/PS Constant';
spec = 'foundation.enum.HumiditySpec.SpecificHumidity';
params = {'capacity_spec_nominal_TL',[E 'CoolingTowerCapacitySpecTL.MassFlow'], ...
    'flow_rate_spec_MA',[E 'CoolingTowerFlowRateSpecMA.MassFlow'],'humidity_spec_MA',spec, ...
    'full_nominal_condition_MA','true','flow_rate_spec_nominal_MA','foundation.enum.mass_volumetric_flow.mass', ...
    'humidity_spec_nominal_MA',spec,'x_w_in_nominal_MA','0.0167'};
rate = [42.7 42.7 36];
p = 101325;
inlet = 308.15;
dry = 307.43;
x = 0.0167;
if any(k==[2 11 12 19 24 30 36 38 44 48])
    params = [params,{'flow_arrangement',[E 'CoolingTowerFlowArrangement.Cross']}];
end
if k==3
    rate(1) = 30;
elseif k==4
    dry = 300.15;
    x = 0.009;
elseif k==5
    rate(2) = 35;
elseif k==6
    rate(3) = 20;
elseif k==7
    rate(3) = 47;
elseif k==8
    inlet = 314.15;
elseif k==9
    inlet = 305.15;
elseif k==10
    p = 94000;
elseif k==11
    p = 107000;
    rate(3) = 24;
elseif k==12
    rate(1) = 48;
    inlet = 311.15;
    x = 0.014;
elseif k==13
    params = [params,{'basin_area_TL','4.5'}];
elseif k==14
    params = [params,{'level_init_TL','0.3','g_TL','9.7'}];
elseif k==15
    params = [params,{'area_B1','0.02','area_A1','0.02'}];
elseif k==16
    params = [params,{'drift_rate_TL','0.004'}];
elseif k==17
    params = [params,{'T_makeup_TL','22'}];
elseif k==18
    params = [params,{'nominal_init_TL','false','T_init_TL','26'}];
elseif k==19
    params = [params,{'nominal_init_TL','false','T_init_TL','33'}];
elseif k==20
    params = [params,{'T_in_nominal_TL','36','T_out_nominal_TL','30.5'}];
elseif k==21
    params = [params,{'T_out_nominal_TL','31'}];
elseif k==22
    params = [params,{'mdot_nominal_TL','38'}];
elseif k==23
    params = [params,{'mdot_nominal_MA','42'}];
elseif k==24
    params = [params,{'mdot_nominal_MA','45','T_out_nominal_TL','31'}];
elseif k==25
    params = [params,{'x_w_in_nominal_MA','0.014'}];
elseif k==26
    params = [params,{'T_in_nominal_MA','31'}];
elseif k==27
    params = [params,{'p_in_nominal_MA','0.097'}];
elseif k==28
    params = [params,{'p_in_nominal_MA','0.108','x_w_in_nominal_MA','0.012'}];
elseif k==29
    rate = [28 27 15];
    dry = 299.15;
    x = 0.013;
elseif k==30
    rate = [40 45 52];
    inlet = 312;
elseif k==31
    rate(1) = 20;
    x = 0.007;
elseif k==32
    dry = 315;
    x = 0.020;
elseif k==33
    params = [params,{'flow_rate_spec_MA',[E 'CoolingTowerFlowRateSpecMA.VolumetricFlow']}];
    rate(3) = 30;
elseif k==34
    params = [params,{'flow_rate_spec_MA',[E 'CoolingTowerFlowRateSpecMA.VolumetricFlow']}];
    rate(3) = 25;
    p = 98000;
    dry = 303.15;
    x = 0.01;
elseif k==35
    params = [params,{'capacity_spec_nominal_TL',[E 'CoolingTowerCapacitySpecTL.VolumetricFlow']}];
elseif k==36
    params = [params,{'flow_rate_spec_nominal_MA','foundation.enum.mass_volumetric_flow.volumetric'}];
elseif k==37
    params = [params,{'humidity_spec_MA','foundation.enum.HumiditySpec.RelativeHumidity'}];
    x = 0.45;
elseif k==38
    params = [params,{'humidity_spec_MA','foundation.enum.HumiditySpec.RelativeHumidity'}];
    x = 0.6;
elseif k==39
    params = [params,{'humidity_spec_MA','foundation.enum.HumiditySpec.MoleFraction'}];
    x = 0.025;
elseif k==40
    params = [params,{'humidity_spec_MA','foundation.enum.HumiditySpec.HumidityRatio'}];
    x = 0.013;
elseif k==41
    params = [params,{'humidity_spec_MA','foundation.enum.HumiditySpec.WetBulbTemperature'}];
    x = 298.71;
elseif k==42
    params = [params,{'humidity_spec_MA','foundation.enum.HumiditySpec.WetBulbTemperature'}];
    x = 296.15;
    dry = 305.15;
elseif any(k==[43 44 45])
    params = [params,{'flow_rate_spec_MA',[E 'CoolingTowerFlowRateSpecMA.FanPower']}];
    power = [7500 3000 9000];
    rate(3) = power(k-42);
    if k==45
        dry = 305.15;
        p = 95000;
    end
elseif k==46
    rate(3) = 12;
    inlet = 313.15;
elseif k==47
    params = [params,{'drift_rate_TL','0.007','T_makeup_TL','18','basin_area_TL','5'}];
    rate(1:2) = [32 31];
elseif k==48
    params = [params,{'mdot_nominal_TL','34','mdot_nominal_MA','40','T_out_nominal_TL','30.8'}];
    rate = [35 33 28];
    inlet = 310.15;
elseif k==49 || k==50
    params = [params,{'flow_rate_spec_MA',[E 'CoolingTowerFlowRateSpecMA.FanPower']}];
    rate(3) = 6200;
    p = 108000;
    dry = 312.15;
    x = 0.011;
    if k==50
        p = 90000;
        rate(3) = 4800;
        x = 0.014;
        dry = 298.15;
    end
elseif k>=51 && k<=54
    setting = [8 6 4 1];
    rate(3) = setting(k-50);
elseif k>=55 && k<=60
    params = [params,{'auto_replenish_TL','false'}];
    provision = [0 0.0002 0.0008 0.0006 0.0004 0.0003];
    make_temp = [290 300 305 292 290 285];
    if k==58
        rate(2) = 45;
        params = [params,{'drift_rate_TL','0.003'}];
    elseif k==59
        rate(1:2) = [36 38];
        dry = 300;
        x = 0.013;
    elseif k==60
        rate(3) = 24;
        params = [params,{'flow_arrangement',[E 'CoolingTowerFlowArrangement.Cross']}];
    end
elseif k>=61
    flow_set = [1 2 5 10 2.5 4.5];
    dry_set = [294.15 300 310 313.15 290 308.15];
    moist_set = [0.009 0.012 0.020 0.025 0.003 0.015];
    p_set = [97000 101325 103000 97000 108000 101325];
    rate(3) = flow_set(k-60);
    dry = dry_set(k-60);
    x = moist_set(k-60);
    p = p_set(k-60);
end
signals = {'inlet','outlet','air','pressure','temperature','humidity'};
values = [rate p dry x];
dimensions = {'kg/s','kg/s','kg/s','Pa','K','1'};
if any(k==[33 34])
    dimensions{3} = 'm^3/s';
elseif any(k==[41 42])
    dimensions{6} = 'K';
elseif any(k==[43 44 45 49 50])
    dimensions{3} = 'W';
end
if k>=55 && k<=60
    signals = [signals,{'makeup','make_temp'}];
    values = [values,provision(k-54),make_temp(k-54)];
    dimensions = [dimensions,{'m^3/s','K'}];
end
for i=1:numel(signals)
    add_block(PS,[model '/' signals{i}],'constant',num(values(i)),'constant_unit',dimensions{i});
end
reservoir = {'reservoir_temperature',num(inlet),'reservoir_temperature_unit','K','area','0.01'};
sensor = [L 'Sensors/Pressure & Temperature Sensor (TL)'];
flow = [L 'Sensors/Flow Rate Sensor (TL)'];
source = [L 'Sources/Flow Rate Source (TL)'];
blocks = {
    {[L 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]}
    {[L 'Elements/Reservoir (TL)'],reservoir,{'n0'},{'L1'},{},[]}
    {source,{'area','0.01'},{'n0','up'},{'L1','R1'},{'inlet'},[]}
    {flow,{'energy_flow_measure','true'},{'up','a'},{'L1','R1'},{},[1 2]}
    {sensor,{'temperature','true'},{'a'},{'L1'},{},[3 4]}
    {flow,{'energy_flow_measure','true'},{'b','low'},{'L1','R1'},{},[5 6]}
    {sensor,{'temperature','true'},{'b'},{'L1'},{},[7 8]}
    {source,{'area','0.01'},{'low','sink'},{'L1','R1'},{'outlet'},[]}
    {[L 'Elements/Reservoir (TL)'],reservoir,{'sink'},{'L1'},{},[]}
    {machine,params,{'a','b'},{'L1','L2'},signals(3:6),[9 10],[3 4 5 6 1 2]}
};
units = {'kg/s','W','Pa','K','kg/s','W','Pa','K','W','kg/s'};
columns = 't_s,m_in_kg_s,phi_in_W,p_a_Pa,T_a_K,m_out_kg_s,phi_out_W,p_b_Pa,T_b_K,Q_W,E_kg_s';
if k>=55 && k<=60
    units{end+1} = 'm';
    columns = [columns ',L_m'];
    blocks{end} = {machine,params,{'a','b'},{'L1','L2'},signals(3:8),[9 10 11],[3 4 5 6 7 8 1 2 9]};
end
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
fprintf('BEGIN %d\n',k);
set_param(model,'Solver','ode23t','MaxStep','0.002','MinStepSizeMsg','error');
out=sim(model,'TimeOut',70);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(units)+1]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,1,101)'))<1e-12);
fprintf('tower %d Q=%.10g E=%.10g p_B=%.10g\n',k,data(1,10),data(1,11),data(end,8));
file = sprintf('simscape_lib_fluid_systems_cooling_tower_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
