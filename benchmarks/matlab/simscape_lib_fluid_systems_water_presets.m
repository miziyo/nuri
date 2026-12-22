function simscape_lib_fluid_systems_water_presets(output_folder,cases,fluids)
% 509a 물을 선택한 유체 물성 블록. 저장조 한 개와 센서들이 같은 절점에 연결된다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:36;
end
if nargin < 3
    fluids = {'IL','TL','2P'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    for fluid=fluids
        water_preset(output_folder,k,fluid{1});
    end
end
end

function water_preset(folder,k,kind)
[~,token] = fileparts(tempname);
model = ['nuri509a_' token];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
pressures = [101325 200000 500000 1000000 5000000 1e7 70000 150000 230000 460000 700000 1200000];
temps = [293.15 303.15 313.15 333.15 343.15 353.15 281.15 297.15 322.15 336.15 358.15 368.15];
slot = mod(k-1,12)+1;
p = pressures(slot);
temp = temps(slot);
settings = {};
if k>24
    p = 65000 + 25000*slot^2;
    temp = 278.15 + 6*slot;
    settings = {'air_dissolution_model','true','air_fraction','0.01'};
elseif k>12
    settings = {'air_fraction','0'};
end
place = {'pressure_spec','foundation.enum.pressure_spec.specified', ...
    'reservoir_pressure',num(p),'reservoir_pressure_unit','Pa'};
transport = {'kinematic_viscosity_measure','true','thermal_conductivity_measure','true','prandtl_number_measure','true'};
if strcmp(kind,'IL')
    family = 'Isothermal Liquid';
    preset = 'Isothermal Liquid Predefined Properties (IL)';
    settings = [settings,{'T',num(temp),'T_unit','K'}];
    if k>24
        settings = [settings,{'polytropic_index','1.4','derate_coeff','1.25'}];
    elseif slot==12
        settings = [settings,{'p_atm','200000','p_atm_unit','Pa'}];
    end
    props = {'bulk_modulus_measure','true','entrained_air_measure','true', ...
        'dynamic_viscosity_measure','true','kinematic_viscosity_measure','true'};
    sensors = {{'Liquid Properties Sensor (IL)',props,1:5}};
    units = {'kg/m^3','Pa','1','Pa*s','m^2/s'};
    columns = 'rho_kg_m3,bulk_Pa,air,mu_Pa_s,nu_m2_s';
elseif strcmp(kind,'TL')
    family = 'Thermal Liquid';
    preset = 'Thermal Liquid Properties (TL)';
    place = [place,{'reservoir_temperature',num(temp),'reservoir_temperature_unit','K'}];
    sensors = {{'Thermodynamic Properties Sensor (TL)',{'internal_energy','true','specific_heat','true'},1:3}, ...
        {'Transport Properties Sensor (TL)',transport,4:7}};
    units = {'J/kg','kg/m^3','J/(kg*K)','Pa*s','m^2/s','W/(m*K)','1'};
    columns = 'u_J_kg,rho_kg_m3,cp_J_kgK,mu_Pa_s,nu_m2_s,k_W_mK,Pr';
else
    family = 'Two-Phase Fluid';
    preset = 'Two-Phase Fluid Predefined Properties (2P)';
    settings = {};
    if k>24
        temp = 510 + 12*slot;
    end
    place = {'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified', ...
        'pressure_atmospheric','false','reservoir_pressure',num(p),'reservoir_pressure_unit','Pa'};
    if k<=12
        place = [place,{'energy_spec','foundation.enum.ReservoirEnergySpec2P.Quality', ...
            'reservoir_quality',num((k-1)/11)}];
    else
        place = [place,{'energy_spec','foundation.enum.ReservoirEnergySpec2P.Temperature', ...
            'reservoir_temperature',num(temp),'reservoir_temperature_unit','K'}];
    end
    thermo = {'temperature','true','enthalpy','true','density','true','specific_volume','true','entropy','true'};
    sensors = {{'Thermodynamic Properties Sensor (2P)',thermo,1:5}, ...
        {'Transport Properties Sensor (2P)',transport,6:9}, ...
        {'Saturation Properties Sensor (2P)',{},10:11}};
    units = {'K','J/kg','kg/m^3','m^3/kg','J/(kg*K)','Pa*s','m^2/s','W/(m*K)','1','K','K'};
    columns = 'temperature_K,h_J_kg,rho_kg_m3,v_m3_kg,s_J_kgK,mu_Pa_s,nu_m2_s,k_W_mK,Pr,TsL_K,TsV_K';
end
lib = ['fl_lib/' family '/'];
blocks = {{[lib 'Elements/Reservoir (' kind ')'],place,{'n0'},{'L1'},{},[]}, ...
    {['SimscapeFluids_lib/' family '/Utilities/' preset],settings,{'n0'},{'R1'},{},[]}};
for j=1:numel(sensors)
    sensor = sensors{j};
    blocks{end+1} = {[lib 'Sensors/' sensor{1}],sensor{2},{'n0'},{'L1'},{},sensor{3}};
end
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(units)+1]) && all(isfinite(data),'all'));
assert(max(abs(data(:,1)-linspace(0,1,101)'))<1e-12);
fprintf('water %s %d',kind,k);
fprintf(' %.12g',data(1,2:end));
fprintf('\n');
file = sprintf('simscape_lib_fluid_systems_water_presets_%s_%02d.csv',kind,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid>=0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'t_s,%s\n',columns);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
