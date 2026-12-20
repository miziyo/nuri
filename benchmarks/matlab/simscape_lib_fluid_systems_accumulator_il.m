function simscape_lib_fluid_systems_accumulator_il(output_folder, variants, cases)
% 504a 등온 액체 축압기의 압력·질량 유량을 충전, 방전, 위·아래 끝 접촉에서 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    variants = {'Gas','Spring'};
end
if nargin < 3
    cases = 1:10;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for name = variants
    for id = cases
        run_accumulator(output_folder,name{1},id);
    end
end
end

function run_accumulator(folder,name,id)
[~,tag] = fileparts(tempname);
model = ['nuri504a_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
base = 'fl_lib/Isothermal Liquid/';
group = 'SimscapeFluids_lib/Isothermal Liquid/Tanks & Accumulators/';
capacity = '0.008';
volume = '0.0025';
preload = '1000000';
full = '3000000';
dead = '0.00004';
exponent = '1.4';
compressibility = 'true';
amplitude = '0.064';
bias = '0';
bulk = '1.5e9';
air = '0';
if id == 2
    compressibility = 'false';
elseif id == 3
    volume = '0.003';
    bulk = '3e8';
    amplitude = '-0.35';
    bias = '0.03';
    preload = '1500000';
    full = '4400000';
    exponent = '1.25';
elseif id == 4 || id == 7
    volume = '1e-5';
    amplitude = '-0.04';
elseif id == 5 || id == 8
    capacity = '0.004';
    volume = '0.00399';
    dead = '0.003';
    if strcmp(name,'Gas')
        volume = '0.00099';
    end
    amplitude = '0.08';
elseif id == 6
    volume = '0.001';
    amplitude = '0.25';
    bias = '-0.12';
    exponent = '1';
elseif id == 9
    air = '0.005';
    amplitude = '0.42';
elseif id == 10
    volume = '0.001';
    amplitude = '250000';
    bias = '1700000';
end
if id == 7 || id == 8
    compressibility = 'false';
end
params = {'capacity',capacity,'capacity_unit','m^3','dynamic_compressibility',compressibility, ...
    'liquid_volume_specify','on','liquid_volume_priority','High','liquid_volume',volume,'liquid_volume_unit','m^3', ...
    'stiff_coeff','1e10','stiff_coeff_unit','Pa/m^3'};
if strcmp(name,'Gas')
    acc = [group 'Gas-Charged Accumulator (IL)'];
    params = [params,{'p_precharge',preload,'p_precharge_unit','Pa','dead_volume',dead,'k_sh',exponent}];
else
    acc = [group 'Spring-Loaded Accumulator (IL)'];
    params = [params,{'p_preload',preload,'p_preload_unit','Pa','p_max',full,'p_max_unit','Pa'}];
end
oil = {'rho_L_atm','870','beta_L_atm',bulk,'beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction',air};
absolute = {'pressure_measure','foundation.enum.pressure_measure.absolute'};
blocks = {
    {[base 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]}
    {[base 'Elements/Reservoir (IL)'],{},{'n0'},{'L1'},{},[]}
    {[base 'Sources/Flow Rate Source (IL)'],{},{'n0','out'},{'L1','R1'},{'supply'},[]}
    {[base 'Sensors/Flow Rate Sensor (IL)'],{},{'out','chamber'},{'L1','R1'},{},1}
    {acc,params,{'chamber'},{'R1'},{},[]}
    {[base 'Sensors/Pressure Sensor (IL)'],absolute,{'chamber'},{'L1'},{},2}
};
if id == 10
    % 저장조와 저항의 조합은 축압기 압력에 따라 실제 유량이 달라진다.
    blocks{2} = {[base 'Elements/Reservoir (IL)'],{'pressure_input','true'},{'n0'},{'L1'},{'supply'},[]};
    loss = {'delta_p_nominal','2e5','delta_p_nominal_unit','Pa','mdot_nominal','0.25','laminar_fraction','0.2'};
    blocks{3} = {[base 'Elements/Flow Resistance (IL)'],loss,{'n0','out'},{'L1','R1'},{},[]};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/supply'], ...
    'amplitude',amplitude,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias',bias);
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','kg/s');
set_param([model '/y2_ps'],'Unit','Pa');
set_param(model,'MinStepSizeMsg','error');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,3]) && all(isfinite(data),'all'));
fprintf('%s %d p %.11g to %.11g Pa, initial %.11g Pa\n',name,id,min(data(:,3)),max(data(:,3)),data(1,3));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_accumulator_il_%s_%d.csv',name,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'t_s,mdot_kg_s,pressure_Pa\n');
fprintf(fid,'%.17e,%.17e,%.17e\n',data');
end
