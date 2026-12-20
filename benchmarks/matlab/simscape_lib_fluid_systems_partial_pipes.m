function simscape_lib_fluid_systems_partial_pipes(output_folder, variants, cases)
% 501h 등온·열액체 관의 액면 높이, 두 포트의 유량과 에너지 유량.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    variants = {'IL','TL'};
end
if nargin < 3
    cases = 1:44;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for name = variants
    for id = cases
        run_pipe(output_folder,name{1},id);
    end
end
end

function run_pipe(folder,name,id)
[~,tag] = fileparts(tempname);
model = ['nuri501h_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
tl = strcmp(name,'TL');
num = @(x) sprintf('%.17g',x);
a = 3e5;
b = 3e5;
supply = 0.2;
drop = 5;
initial = 5;
length = 5;
area = 0.01;
diameter = 0.1128;
additional = 1;
rho = 870;
nu = 2e-5;
temperature = [293.15 293.15 293.15];
params = {};
if id == 2
    b = 4e5;
elseif id == 3
    a = 4e5;
elseif id == 4
    b = 3.4e5;
elseif id == 5
    b = 5e5;
    supply = 0;
elseif id >= 6
    length = 10;
    additional = 3;
    area = 0.00023;
    diameter = 0.014;
    drop = 3;
    initial = 3;
    params = {'shape_factor','78','roughness','2e-5','Re_lam','1600','Re_tur','3600'};
    if id >= 7 && id <= 14
        supply = 0;
    end
    if id >= 8 && id <= 14
        initial = 1.5;
    end
    if id == 9 || id == 16
        b = 3.5e5;
    elseif id == 10 || id == 17
        b = 3.12e5;
    elseif id == 11 || id == 18
        a = 3.2e5;
    elseif id == 12 || id == 19
        temperature = [320 338 310];
        nu = 6e-5;
        rho = 810;
    elseif id == 13 || id == 20
        b = 4e5;
        temperature = [320 338 310];
        params = [params,{'g','3.72'}];
    elseif id == 14
        b = 6e5;
        initial = 2.9;
        supply = -0.1;
    elseif id == 15
        a = 4e5;
    end
end
bulk = 1.5e9;
air = 0;
if id >= 21 && id <= 29
    bulk = 1.5e7;
    p = [1e5 3e5 7e5 3e5 5e5 1e5 3e5 3e5 2e5];
    q = [3e5 1e5 2e5 3.5e5 6e5 2e5 1.8e5 4e5 2e5];
    a = p(id-20);
    b = q(id-20);
    if id >= 24 && id <= 26
        supply = 0;
        initial = 1.5;
    end
    if id >= 27
        air = 0.025;
    end
    temperature = [333 301 312];
elseif id == 30 || id == 31
    initial = 1.1;
    supply = -1e-5;
    if id == 31
        b = 3.8e5;
    end
elseif id == 32
    initial = 0.12;
    if tl
        initial = 0.4;
    end
    supply = 0;
    params = [params,{'level_check','simscape.enum.assert.action.none'}];
elseif id == 33
    a = 4e5;
    temperature = [360 275 302];
elseif id == 34
    b = 4e5;
    temperature = [275 360 302];
elseif id == 35
    a = 2e5;
    b = 2e5;
    params = [params,{'g','1e-5'}];
elseif id == 36
    a = 2e5;
    b = 2e5;
    temperature = [348 355 308];
    params = [params,{'g','1e-5'}];
end
if id == 39
    temperature = [332 300 317];
elseif id == 40 || id == 41
    initial = 1.5;
    supply = 0;
    if id == 41
        b = 4.2e5;
    end
elseif id == 43 || id == 44
    initial = 0;
    supply = 0;
    b = 3.12e5;
    if id == 44
        b = 3.5e5;
    end
    params = [params,{'level_check','simscape.enum.assert.action.none'}];
end
params = [params,{'length',num(length),'length_add',num(additional),'area',num(area),'Dh',num(diameter), ...
    'elevation_drop',num(drop),'level_init',num(initial)}];
fixed = @(p) {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(p),'reservoir_pressure_unit','Pa'};
if tl
    base = 'fl_lib/Thermal Liquid/';
    path = 'SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Partially Filled Pipe (TL)';
    params = [params,{'T0',num(temperature(3)),'T0_unit','K'}];
    reservoir = @(p,j) [fixed(p),{'reservoir_temperature',num(temperature(j)),'reservoir_temperature_unit','K','area',num(area)}];
    prop = {[base 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]};
    sensor = {'energy_flow_measure','true'};
    units = {'kg/s','W','kg/s','W','m'};
    header = 't_s,ma_kg_s,phi_A_W,mb_kg_s,phi_B_W,level_m';
    cols = [1 2];
else
    base = 'fl_lib/Isothermal Liquid/';
    path = 'SimscapeFluids_lib/Isothermal Liquid/Pipes & Fittings/Partially Filled Pipe (IL)';
    oil = {'rho_L_atm',num(rho),'beta_L_atm',num(bulk),'beta_L_atm_unit','Pa','nu_atm',num(nu),'air_fraction',num(air)};
    prop = {[base 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]};
    reservoir = @(p,j) fixed(p);
    sensor = {};
    units = {'kg/s','kg/s','m'};
    header = 't_s,ma_kg_s,mb_kg_s,level_m';
    cols = 1;
end
source = [base 'Elements/Reservoir (' name ')'];
measure = [base 'Sensors/Flow Rate Sensor (' name ')'];
blocks = {
    prop
    {source,reservoir(a,1),{'n0'},{'L1'},{},[]}
    {source,reservoir(b,2),{'n1'},{'L1'},{},[]}
    {measure,sensor,{'n0','a'},{'L1','R1'},{},cols}
    {measure,sensor,{'n1','b'},{'L1','R1'},{},cols+numel(cols)}
    {path,params,{'a','b'},{'L2','R2'},{'submerged'},numel(units)}
    };
if id >= 37 && id <= 41
    amp = [5e4 5e3 4e4 9e3 2e4];
    transient = {'pressure_input','true'};
    if tl
        transient = [transient,{'area',num(area),'reservoir_temperature',num(temperature(1)),'reservoir_temperature_unit','K'}];
    end
    blocks{2} = {source,transient,{'n0'},{'L1'},{'pressure'},[]};
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/pressure'], ...
        'amplitude',num(amp(id-36)),'frequency_SI','1','frequency_SI_unit','Hz','phase','0','bias',num(a));
end
if id == 42
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave',[model '/submerged'], ...
        'amplitude','0.2','frequency_SI','0.5','frequency_SI_unit','Hz','phase',num(pi/2),'bias','0');
else
    add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/submerged'],'constant',num(supply),'constant_unit','m');
end
nuri_lib_fluid_systems_wire(model,blocks);
for j = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,j),'Unit',units{j});
end
set_param(model,'MinStepSizeMsg','error');
if tl && id == 39
    set_param(model,'Solver','ode23t','MaxStep','0.002');
end
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
fprintf('%s %d A %.12g B %.12g height %.12g %.12g\n',name,id,data(1,2),data(1,3+tl),data([1 end],end));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_partial_pipes_%s_%02d.csv',name,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
