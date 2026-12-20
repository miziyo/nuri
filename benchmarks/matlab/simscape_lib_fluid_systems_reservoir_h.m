function simscape_lib_fluid_systems_reservoir_h(output_folder, cases)
% 505b 압력 저장조의 양쪽 압력, 체적 유량과 잔량을 동시에 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:24;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for k = cases
    run_reservoir(output_folder,k);
end
end

function run_reservoir(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri505b_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(value) sprintf('%.17g',value);
H = 'fl_lib/Hydraulic/';
PS = 'fl_lib/Physical Signals/Sources/';
q1 = [0 0.001 -0.001 0 0 1e-9 1e-7 1e-6 5e-6 1e-5 -1e-5 2e-5 0 0 0 0 0 0 0 0 0 0 0 0];
q2 = [0 0 0 0.001 -0.001 0 0 0 0 0 0 0 0 0 0 0 0 -0.001 0.0003 -0.0002 0 -0.0002 0.0003 0];
amp = [zeros(1,12) 0.001 1e-5 0.002 0.001 0.001 0.0003 2e-5 5e-5 0 0 0 0];
params = {};
rho = 870;
nu = 2e-5;
if k >= 15
    params = {'press','3e5','ret_diam','0.012','loss_coeff','2.5','init_volume','0.008'};
    if k == 16
        params = [params {'loss_coeff','0.2'}];
    elseif k == 17
        rho = 990;
        nu = 6e-5;
    elseif k == 18
        params = [params {'init_volume','0.0004'}];
    elseif k == 19
        nu = 8e-5;
    elseif k == 20
        params = [params {'ret_diam','0.032','loss_coeff','3'}];
    end
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
if k >= 21
    p = [1e6 0 3e5 300050];
    add_block([PS 'PS Constant'],[model '/q1'],'constant',num(p(k-20)),'constant_unit','Pa');
elseif amp(k) == 0
    add_block([PS 'PS Constant'],[model '/q1'],'constant',num(q1(k)),'constant_unit','m^3/s');
else
    add_block([PS 'PS Sine Wave'],[model '/q1'],'amplitude',num(amp(k)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(q1(k)));
end
add_block([PS 'PS Constant'],[model '/q2'],'constant',num(q2(k)),'constant_unit','m^3/s');
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {[H 'Hydraulic Sources/Hydraulic Flow Rate Source'],{},{'ref','n0'},{'R2','L1'},{'q1'},[]}
    {[H 'Hydraulic Sources/Hydraulic Flow Rate Source'],{},{'ref','n1'},{'R2','L1'},{'q2'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n1','b'},{'L1','R2'},{},[3 4]}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'a','ref'},{'L1','R1'},{},5}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'b','ref'},{'L1','R1'},{},6}
    {'sh_lib/Hydraulic Utilities/Reservoir',params,{'a','b'},{'L3','L2'},{},7}
    };
if k >= 21
    blocks{3} = {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','drive'},{'R2','L1'},{'q1'},[]};
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'], ...
        {'resistance','5e8'},{'drive','n0'},{'L1','R1'},{},[]};
end
header = 't_s,q_return_m3_s,mdot_return_kg_s,q_supply_m3_s,mdot_supply_kg_s,p_return_Pa,p_supply_Pa,volume_m3';
nuri_lib_fluid_systems_wire(model,blocks);
for port = [1 3]
    set_param(sprintf('%s/y%d_ps',model,port),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,port+1),'Unit','kg/s');
end
set_param([model '/y5_ps'],'Unit','Pa');
set_param([model '/y6_ps'],'Unit','Pa');
set_param([model '/y7_ps'],'Unit','m^3');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_reservoir_h_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d q %.12g %.12g p %.12g %.12g V %.12g\n',k,data(26,[2 4 6 7]),data(end,8));
end
