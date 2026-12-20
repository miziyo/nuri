function simscape_lib_fluid_systems_pipelines_h(output_folder,cases,types)
% 501f 압축성 관과 분할 관 양 끝의 유입 체적·질량 유량을 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:16;
end
if nargin < 3
    types = {'Pipe','Low','Variable','Segments','LowSegments'};
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for entry = types
    for k = cases
        run_pipe(output_folder,entry{1},k);
    end
end
end

function run_pipe(folder,kind,k)
[~,tag] = fileparts(tempname);
model = ['nuri501f_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
H = 'fl_lib/Hydraulic/';
PS = 'fl_lib/Physical Signals/Sources/';
segmented = contains(kind,'Segments');
low = startsWith(kind,'Low') || strcmp(kind,'Variable');
path = 'sh_lib/Pipelines/Hydraulic Pipeline';
ports = {'L1','R1'};
inputs = {};
rho = 870;
nu = 2e-5;
alpha = 0.01;
pa = [1.2e5 8e4 1e5 1e5 1e5 1.5e5 2e5 1e5 1e5 1.1e5 1.1e5 1e5 1e5 1e5 1e5 1e5];
pb = [1e5 1e5 1.25e5 1e5 1e5 1.5e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5];
amp = [0 0 0 20000 7e4 0 8e4 10000 2e4 0 3e4 1e5 5e4 2e4 5e4 2e4];
initial = 1e5;
za = 0;
zb = 0;
if k == 5 || k == 8
    za = 0.4;
    zb = 1.2;
elseif k == 6
    initial = 1.1e5;
    alpha = 0.025;
elseif k == 7 || k == 9
    za = 1.5;
    zb = -0.25;
elseif k == 10
    alpha = 0;
elseif k == 11
    rho = 980;
    nu = 9e-6;
elseif k == 16
    initial = 8.5e4;
    za = 0.15;
    zb = -0.09;
end
params = {};
if k >= 12
    params = {'length','12','length_ad','2.4','d_in','0.015','roughness','2e-5','Re_lam','1600','Re_turb','3600'};
end
if segmented
    n = 1 + (k >= 8) + (k >= 12);
    flow = 2e-5*(k == 16);
    params = [params,{'segm_num',num(n)}];
    if low
        path = 'sh_lib/Low-Pressure Blocks/Segmented Pipe LP';
        params = [params,{'p0_vec',mat2str(initial*ones(1,n)),'q0',num(flow)}];
    else
        path = 'sh_lib/Pipelines/Segmented Pipeline';
        params = [params,{'initial_pressure',num(initial),'initial_flow_rate',num(flow)}];
    end
else
    if low
        path = 'sh_lib/Low-Pressure Blocks/Hydraulic Pipe LP';
        params = [params,{'p0',num(initial)}];
    else
        params = [params,{'initial_pressure',num(initial)}];
    end
    if ismember(k,[13 14])
        shape = 'foundation.enum.pipeCrossSection.noncircular';
        if low
            shape = '2';
        end
        params = [params,{'cs_type',shape,'area','0.00023','D_h','0.014','s_factor','78'}];
    end
end
if ismember(k,[14 15 16])
    wall = 'foundation.enum.chamber_spec.flexible';
    if low && ~segmented
        wall = '2';
    end
    params = [params,{'wall_type',wall,'pr_r_coef','2e-10','time_const','0.008'}];
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha',num(alpha),'suppress_warning','true'};
add_block([PS 'PS Sine Wave'],[model '/pa'],'bias',num(pa(k)),'amplitude',num(amp(k)), ...
    'phase','0','frequency_SI','50','frequency_SI_unit','Hz');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb(k)),'constant_unit','Pa');
if strcmp(kind,'Variable')
    path = [path ' with Variable Elevation'];
    inputs = {'za','zb'};
    ports = {'L2','R2'};
    if k >= 12
        add_block([PS 'PS Sine Wave'],[model '/za'],'bias',num(za),'amplitude','0.35', ...
            'phase','0','frequency_SI','50','frequency_SI_unit','Hz');
        add_block([PS 'PS Sine Wave'],[model '/zb'],'bias',num(zb),'amplitude','0.6', ...
            'phase','0','frequency_SI','100','frequency_SI_unit','Hz');
    else
        add_block([PS 'PS Constant'],[model '/za'],'constant',num(za),'constant_unit','m');
        add_block([PS 'PS Constant'],[model '/zb'],'constant',num(zb),'constant_unit','m');
    end
elseif low
    params = [params,{'elevation_A',num(za),'elevation_B',num(zb)}];
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
meter = [H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'];
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {pressure,{},{'ref','n1'},{'R2','L1'},{'pb'},[]}
    {meter,{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {meter,{},{'n1','b'},{'L1','R2'},{},[3 4]}
    {path,params,{'a','b'},ports,inputs,[]}
    };
header = 't_s,q_A_m3_s,mdot_A_kg_s,q_B_m3_s,mdot_B_kg_s';
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'StopTime','0.02','OutputTimes','linspace(0,0.02,101)','MaxStep','0.0002');
for j = [1 3]
    set_param(sprintf('%s/y%d_ps',model,j),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,j+1),'Unit','kg/s');
end
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_pipelines_h_%s_%02d.csv',kind,k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%s %d %.12g %.12g %.12g %.12g\n',kind,k,data(1,[2 4]),data(end,[2 4]));
end
