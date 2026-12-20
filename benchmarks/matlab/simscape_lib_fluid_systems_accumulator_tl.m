function simscape_lib_fluid_systems_accumulator_tl(output_folder, cases)
% 504b 열액체 축압기의 유량·경계 온도와 내부 온도를 구분한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:9;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for id = cases
    run_accumulator(output_folder,id);
end
end

function run_accumulator(folder,id)
[~,tag] = fileparts(tempname);
model = ['nuri504b_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
base = 'fl_lib/Thermal Liquid/';
group = 'SimscapeFluids_lib/Thermal Liquid/Tanks & Accumulators/';
capacity = '0.008';
volume = '0.0025';
preload = '900000';
dead = '0.00004';
exponent = '1.4';
amplitude = '0.064';
bias = '0';
supply = '330';
initial = '310';
heat = '0';
damping = '1e10';
area = '0.01';
if id == 2
    amplitude = '-0.125';
    supply = '300';
    initial = '348';
    heat = '1250';
elseif id == 3
    volume = '0.003';
    amplitude = '-0.35';
    bias = '0.03';
    preload = '1500000';
    exponent = '1.25';
    heat = '-800';
elseif id == 4
    volume = '0.0015';
    amplitude = '0';
    heat = '3500';
elseif id == 5 || id == 6
    capacity = '0.004';
    volume = '0.00099';
    dead = '0.003';
    amplitude = '0.08';
    if id == 6
        damping = '1e13';
    end
elseif id == 7
    volume = '0.0008';
    amplitude = '0.35';
    bias = '0.12';
    area = '0.0008';
    exponent = '1';
elseif id == 8
    volume = '0.001';
    amplitude = '250000';
    bias = '1700000';
elseif id == 9
    volume = '0.000015';
    supply = '310';
    amplitude = '-0.04';
end
params = {'capacity',capacity,'capacity_unit','m^3','p_precharge_gauge',preload,'p_precharge_gauge_unit','Pa', ...
    'dead_volume',dead,'k_sh',exponent,'area',area,'T_I_specify','on','T_I_priority','High','T_I',initial,'T_I_unit','K', ...
    'liquid_volume_specify','on','liquid_volume_priority','High','liquid_volume',volume,'liquid_volume_unit','m^3', ...
    'stiff_coeff','1e10','stiff_coeff_unit','Pa/m^3','damping_coeff',damping,'damping_coeff_unit','Pa*s/m^6'};
reservoir = {'reservoir_temperature',supply,'reservoir_temperature_unit','K','area',area};
temperature = {'temperature_measure','foundation.enum.MeasurementReference.absolute'};
blocks = {
    {[base 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]}
    {[base 'Elements/Reservoir (TL)'],reservoir,{'n0'},{'L1'},{},[]}
    {[base 'Sources/Flow Rate Source (TL)'],{'area',area},{'n0','out'},{'L1','R1'},{'supply'},[]}
    {[base 'Sensors/Flow Rate Sensor (TL)'],{'energy_flow_measure','true'},{'out','chamber'},{'L1','R1'},{},[1 2]}
    {[group 'Gas-Charged Accumulator (TL)'],params,{'chamber','wall'},{'R1','R2'},{},[]}
    {[base 'Sensors/Pressure & Temperature Sensor (TL)'],{'temperature','true'},{'chamber'},{'L1'},{},[3 4]}
    {'fl_lib/Thermal/Thermal Sensors/Temperature Sensor',temperature,{'wall'},{'L1'},{},5}
    {'fl_lib/Thermal/Thermal Elements/Thermal Reference',{},{'ref'},{'L1'},{},[]}
    {'fl_lib/Thermal/Thermal Sources/Heat Flow Rate Source',{'heat_flow',heat,'heat_flow_unit','W'}, ...
        {'wall','ref'},{'L1','R1'},{},[]}
};
if id == 8
    blocks{2} = {[base 'Elements/Reservoir (TL)'],[reservoir,{'pressure_input','true'}],{'n0'},{'L1'},{'supply'},[]};
    loss = {'delta_p_nominal','2e5','delta_p_nominal_unit','Pa','mdot_nominal','0.25','laminar_fraction','0.2','area',area};
    blocks{3} = {[base 'Elements/Flow Resistance (TL)'],loss,{'n0','out'},{'L1','R1'},{},[]};
end
add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/supply'], ...
    'amplitude',amplitude,'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias',bias);
nuri_lib_fluid_systems_wire(model,blocks);
units = {'kg/s','W','Pa','K','K'};
for j = 1:5
    set_param([model '/y' num2str(j) '_ps'],'Unit',units{j});
end
set_param(model,'MinStepSizeMsg','error');
if id == 5 || id == 6 || id == 9
    set_param(model,'Solver','ode23tb');
end
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,6]) && all(isfinite(data),'all'));
fprintf('%d p %.11g to %.11g Pa, initial %.11g Pa T_I %.11g K\n',id,min(data(:,4)),max(data(:,4)),data(1,4),data(end,6));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_accumulator_tl_%d.csv',id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'t_s,mdot_kg_s,power_W,pressure_Pa,port_temperature_K,temperature_K\n');
fprintf(fid,'%.17e,%.17e,%.17e,%.17e,%.17e,%.17e\n',data');
end
