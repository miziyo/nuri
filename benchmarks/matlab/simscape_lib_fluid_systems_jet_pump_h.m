function simscape_lib_fluid_systems_jet_pump_h(output_folder, cases)
% 503m 제트 펌프의 구동·흡입·토출 압력과 양쪽 유량을 기록한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:33;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for k = cases
    run_jet(output_folder,k);
end
end

function run_jet(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri503m_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(value) sprintf('%.17g',value);
H = 'fl_lib/Hydraulic/';
PS = 'fl_lib/Physical Signals/Sources/';
pa = [1e6 5e5 4e5 8e5 2e6 3.5e5 3.2e5 3.1e5 3.01e5 3.001e5 300010 300005 6e5 1e6 1e6 1e6 1e6 1e6 6e5 1.6e6 8e5 8e5 8e5 8e5 4e5 4e5 4e5 4e5 4e5 4e5 300005 300005 300005];
ps = [2.9e5 3e5 3e5 2.6e5 2.5e5 3e5 3e5 3e5 3e5 3e5 3e5 3e5 2e5 2.9e5 2.9e5 2.9e5 2.9e5 2.9e5 0 9.9e5 2.9e5 2.9e5 3e5 3e5 3.1e5 3.5e5 2.5e5 2.1e5 1e5 0 3e5 3e5 3e5];
params = {};
rho = 870;
nu = 2e-5;
p = 3e5;
if k == 14
    params = {'A_n','7e-5','A_th','2e-4'};
elseif k == 15
    params = {'a','0.5'};
elseif k == 16
    params = {'K_n','0.25','K_en','0.1','K_th','0.2','K_di','0.4'};
elseif k == 17
    rho = 980;
elseif k == 18
    nu = 5e-5;
elseif k == 19
    p = 0;
elseif k == 20
    p = 1e6;
elseif k == 31
    params = {'K_n','0.3'};
elseif k == 32
    params = {'A_n','7e-5'};
elseif k == 33
    rho = 980;
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
add_block([PS 'PS Constant'],[model '/pd'],'constant',num(p),'constant_unit','Pa');
if k >= 21 && k <= 24
    amplitude = [1e5 2e5 4e5 3e5];
    add_block([PS 'PS Sine Wave'],[model '/pa'],'amplitude',num(amplitude(k-20)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(pa(k)));
else
    add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa(k)),'constant_unit','Pa');
end
add_block([PS 'PS Constant'],[model '/ps'],'constant',num(ps(k)),'constant_unit','Pa');
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','n1'},{'R2','L1'},{'ps'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n1','b'},{'L1','R2'},{},[3 4]}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'a','ref'},{'L1','R1'},{},5}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'b','ref'},{'L1','R1'},{},6}
    {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','d'},{'R2','L1'},{'pd'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'d','ref'},{'L1','R1'},{},7}
    {'sh_lib/Pumps and Motors/Jet Pump',params,{'a','b','d'},{'L1','L2','R1'},{},[]}
    };
if k == 24
    blocks{6}{3} = {'line','b'};
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'],{'resistance','1e7'},{'n1','line'},{'L1','R1'},{},[]};
end
header = 't_s,q_A_m3_s,mdot_A_kg_s,q_S_m3_s,mdot_S_kg_s,p_A_Pa,p_S_Pa,p_D_Pa';
nuri_lib_fluid_systems_wire(model,blocks);
for port = [1 3]
    set_param(sprintf('%s/y%d_ps',model,port),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,port+1),'Unit','kg/s');
end
set_param([model '/y5_ps'],'Unit','Pa');
set_param([model '/y6_ps'],'Unit','Pa');
set_param([model '/y7_ps'],'Unit','Pa');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_jet_pump_h_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d q %.12g %.12g p %.12g %.12g pd %.12g\n',k,data(26,[2 4 6 7]),data(end,8));
end
