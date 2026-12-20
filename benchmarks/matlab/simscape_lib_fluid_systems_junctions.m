function simscape_lib_fluid_systems_junctions(output_folder, variants, shapes, cases)
% 500l T·Y·십자 이음. 질량·에너지·수증기 유량은 이음으로 들어올 때 양수다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    variants = {'IL','TL','MA'};
end
if nargin < 3
    shapes = {'T','Y','Cross'};
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for name = variants
    for shape = shapes
        if nargin < 4
            sizes = struct('T',24,'Y',4,'Cross',22);
            cases = 1:sizes.(shape{1});
        end
        for id = cases
            run_junction(output_folder,name{1},shape{1},id);
        end
    end
end
end

function run_junction(folder,name,shape,id)
[~,tag] = fileparts(tempname);
model = ['nuri500l_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
air = strcmp(name,'MA');
tl = strcmp(name,'TL');
cross = strcmp(shape,'Cross');
tee = strcmp(shape,'T');
domain = struct('IL','Isothermal Liquid','TL','Thermal Liquid','MA','Moist Air');
base = ['fl_lib/' domain.(name) '/'];
enums = ['fluids.' lower(strrep(domain.(name),' ','_')) '.pipes_fittings.enum.'];
n = 3 + cross;
labels = 'ABCD';
side = 0.00016;
main = 0.00033;
constant = tee && id >= 13 && id <= 18;
slow = (tee && id > 18) || (cross && id > 8 && id <= 16) || (strcmp(shape,'Y') && id > 2);
if tee || cross
    ref = mod(id-1,n)+1;
    split = mod(id-1,2*n) < n;
else
    ref = 2;
    split = mod(id,2) == 1;
end
type = 'Custom';
if tee && id <= 6
    type = 'Crane';
    if id == 1 || id == 4
        main = 0.01;
        side = 0.01;
    end
elseif constant
    type = 'Constant';
end
params = {'area_main',num(main),'junction_spec',[enums shape 'LossCoefficientModel.' type]};
if cross
    if id >= 17
        ref = mod(id-17,4)+1;
    end
    areas = [main side main side];
    selectors = {'L1','L2','R1','R2'};
    params = [params,{'area_side',num(side),'k_diverging_straight','[0.65,0.84]', ...
        'k_diverging_turning','[1.7,1.4]','k_converging_straight','[0.91,0.52]', ...
        'k_converging_turning','[2.3,1.91]','enable_perpendicular','true','enable_colliding','true', ...
        'k_perpendicular_straight','[0.81,1.19]','k_perpendicular_turning_in','[1.21,1.62]', ...
        'k_perpendicular_turning_out','[1.68,2.01]','k_colliding_straight','[1.83,1.45]', ...
        'k_colliding_turning','[2.28,1.29]'}];
else
    areas = [main main side];
    selectors = {'L1','R1','R2'};
    params = [params,{'area_branch',num(side)}];
    if strcmp(type,'Custom')
        params = [params,{'k_main_diverge','0.65','k_branch_diverge','1.7', ...
            'k_main_converge','0.91','k_branch_converge','2.3'}];
    elseif constant
        params = [params,{'loss_coeff_A','0.88','loss_coeff_B','1.37','loss_coeff_C','2.63'}];
    end
end
if ~constant
    mode = 'ConvergingTo';
    if split
        mode = 'DivergingFrom';
    end
    config = [mode labels(ref)];
    if cross && id > 16
        modes = {'PerpendicularAInFirst','PerpendicularBInFirst','PerpendicularCInFirst', ...
            'PerpendicularDInFirst','CollidingToBranch','CollidingToMain'};
        config = modes{id-16};
    end
    params = [params,{'set_initial_config','true','initial_config', ...
        [enums 'Initial' shape 'JunctionConfiguration.' config]}];
end
scale = 22000;
p0 = 4e5;
temperature = [307 307 307 307];
humidity = [0.004 0.004 0.004 0.004];
if (id > 2 && ~slow) || strcmp(shape,'Y')
    temperature = [326 301 318 331];
    humidity = [0.006 0.003 0.004 0.009];
end
if air
    scale = 800;
    p0 = 1.25e5;
    if constant
        p0 = 101325;
    end
end
if slow
    scale = 1;
    if air
        scale = 4;
    end
end
pressures = p0 + (2*split-1)*scale*[0.31 0.13 0 0.19];
pressures(ref) = p0 + (2*split-1)*scale;
if cross && id >= 17
    values = [0 0.15 -1 -0.83];
    if id >= 21
        values = [0 -0.94 0.15 -0.72];
    end
    pressures = p0 + scale*circshift(values,ref-1);
end
path = ['SimscapeFluids_lib/' domain.(name) '/Pipes & Fittings/' shape '-Junction (' name ')'];
nodes = {'a','b','c','d'};
if air
    table = moist_air_basic_models('P0');
    prop = {[base 'Utilities/Moist Air Properties (MA)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]};
    sensor = {'energy_flow_measure','true','vapor_flow_measure','true'};
    order = [3 1 2];
    units = {'kg/s','W','kg/s'};
elseif tl
    prop = {[base 'Utilities/Thermal Liquid Settings (TL)'],nuri_lib_fluid_systems_water(),{'n0'},{'R1'},{},[]};
    sensor = {'energy_flow_measure','true'};
    order = [1 2];
    units = {'kg/s','W'};
else
    oil = {'rho_L_atm','870','beta_L_atm','1.5e9','beta_L_atm_unit','Pa','nu_atm','2e-5','air_fraction','0'};
    prop = {[base 'Utilities/Isothermal Liquid Properties (IL)'],oil,{'n0'},{'R1'},{},[]};
    sensor = {};
    order = 1;
    units = {'kg/s'};
end
blocks = {prop;{path,params,nodes(1:n),selectors,{},[]}};
header = 't_s';
for j = 1:n
    fixed = {'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_pressure',num(pressures(j)), ...
        'reservoir_pressure_unit','Pa'};
    header = [header ',m_' labels(j) '_kg_s'];
    if tl || air
        fixed = [fixed,{'reservoir_temperature',num(temperature(j)),'reservoir_temperature_unit','K'}];
        header = [header ',phi_' labels(j) '_W'];
    end
    if air
        fixed = [fixed,{'area_A',num(areas(j)),'temperature_spec','foundation.enum.temperature_spec.specified', ...
            'humidity_spec','foundation.enum.HumiditySpec.SpecificHumidity','reservoir_x_w',num(humidity(j))}];
        header = [header ',vapor_' labels(j) '_kg_s'];
    elseif tl
        fixed = [fixed,{'area',num(areas(j))}];
    end
    node = sprintf('n%d',j-1);
    blocks{end+1} = {[base 'Elements/Reservoir (' name ')'],fixed,{node},{'L1'},{},[]};
    blocks{end+1} = {[base 'Sensors/Flow Rate Sensor (' name ')'],sensor,{node,nodes{j}}, ...
        {'L1','R1'},{},order+(j-1)*numel(units)};
end
nuri_lib_fluid_systems_wire(model,blocks);
units = repmat(units,1,n);
for j = 1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,j),'Unit',units{j});
end
set_param(model,'MinStepSizeMsg','error');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,1+numel(units)]) && all(isfinite(data),'all'));
fprintf('%s %s %d A %.12g B %.12g end %.12g\n',name,shape,id,data(1,2),data(1,2+numel(order)),data(end,2));
fid = fopen(fullfile(folder,sprintf('simscape_lib_fluid_systems_junctions_%s_%s_%02d.csv',name,shape,id)),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fprintf(fid,[repmat('%.17e,',1,numel(units)) '%.17e\n'],data');
end
