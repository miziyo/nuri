function simscape_lib_fluid_systems_partial_lp(output_folder,cases)
% 501g 상부 탱크 잔량에 따른 수직관 수위, 두 끝의 체적·질량 유량.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:36;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for k = cases
    run_partial(output_folder,k);
end
end

function run_partial(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri501g_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
H = 'fl_lib/Hydraulic/';
PS = 'fl_lib/Physical Signals/Sources/';
pa = [1e5 1e5 1e5 1e5 1e5 1e5 1.2e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5];
pb = [1e5 9e5 1e5 9e5 1e5 1e5 1e5 1.12e5 1e5 2.2e5 1e5 1e5 1e5 1e5 1e5 1.12e5];
v = [1 1 0 0 1e-4 9e-5 0 0 0 0 0 0 1e-4 9e-5 1 1];
pa(17:29) = [1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1.5e5 1e5 1e5 1e5 1e5];
pb(17:29) = [1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5 1e5];
v(17:29) = [0 1 1 0.000100000001 0.0001001 0.00011 0.001 1 0 0 0 0 0];
pa(30:35) = [1e5 1e5 1e5 1e5 1e5 1e5];
pb(30:35) = [1e5 1e5 1.3e5 1.2e5 1.4e5 1e5];
v(30:35) = [0.00014 0.00014 0 0 0 0];
pa(36) = 1e5;
pb(36) = 1e5 + 870*9.80665*3;
v(36) = 1;
amplitude = 0;
if k == 17 || k == 18
    amplitude = 20000;
elseif k == 19
    amplitude = 8e4;
elseif k == 24
    amplitude = 2.2e5;
elseif k == 28 || k == 29
    amplitude = 5e4;
elseif k == 31
    amplitude = 3e4;
elseif k >= 32 && k <= 35
    amplitude = 5e4;
end
rho = 870;
nu = 2e-5;
params = {};
if k >= 7
    params = {'length','10','length_ad','3','elevation_A','4','elevation_B','1','d_in','0.03'};
end
if k >= 11 && k <= 23
    params = [params,{'cs_type','2','D_h','0.014','area','0.00023','s_factor','78', ...
        'roughness','2e-5','Re_lam','1600','Re_turb','3600'}];
end
if k == 25 || k == 26 || k == 29
    params = [params,{'minimum_volume','0.0066'}];
elseif k == 35
    params = [params,{'length','4.5','d_in','0.018','length_ad','2','elevation_A','0.5','elevation_B','-0.6'}];
elseif k == 27
    params = [params,{'d_in','0.011','elevation_A','3.2','length_ad','0.5','minimum_volume','0.0003'}];
end
if k == 9
    rho = 980;
    nu = 8e-5;
elseif k == 12 || k == 16
    nu = 5e-5;
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
if amplitude == 0
    add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa(k)),'constant_unit','Pa');
else
    add_block([PS 'PS Sine Wave'],[model '/pa'],'bias',num(pa(k)),'amplitude',num(amplitude), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz');
end
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb(k)),'constant_unit','Pa');
if k == 30 || k == 31
    add_block([PS 'PS Sine Wave'],[model '/vol'],'bias',num(v(k)),'amplitude','0.0001', ...
        'phase','0','frequency_SI','2','frequency_SI_unit','Hz');
else
    add_block([PS 'PS Constant'],[model '/vol'],'constant',num(v(k)),'constant_unit','m^3');
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
sensor = [H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'];
block = 'sh_lib/Low-Pressure Blocks/Partially Filled Vertical Pipe LP';
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {pressure,{},{'ref','n1'},{'R2','L1'},{'pb'},[]}
    {sensor,{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {sensor,{},{'b','n1'},{'L1','R2'},{},[3 4]}
    {block,params,{'a','b'},{'L2','R2'},{'vol'},5}
    };
header = 't_s,qa_m3_s,ma_kg_s,qb_m3_s,mb_kg_s,level_m';
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','m^3/s');
set_param([model '/y4_ps'],'Unit','kg/s');
set_param([model '/y5_ps'],'Unit','m');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_partial_lp_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d q %.12g %.12g h %.12g %.12g\n',k,data(1,2),data(1,4),data([1 end],6));
end
