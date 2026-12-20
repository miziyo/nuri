function simscape_lib_fluid_systems_accumulator_h(output_folder, cases, types)
% 504e 가스·스프링 축압기의 충전·방전과 양쪽 한계에서의 압력을 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = [];
end
if nargin < 3
    types = {'Gas','Spring'};
end
for entry = types
    kind = entry{1};
    subset = cases;
    if isempty(subset)
        subset = 1:20;
    end
    for k = subset
        [model,header] = accumulator_circuit(kind,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(abs(data(end,1)-1)<1e-12,'Incomplete run at t = %.12g',data(end,1));
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_accumulator_h_%s_%02d.csv',kind,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: min=%.12g max=%.12g\n',kind,k,min(data(:,4)),max(data(:,4)));
        clear closer cleanup
    end
end
end

function [model,header] = accumulator_circuit(kind,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri504e_%d_%d',k,randi(1e9));
new_system(model);
gas = strcmp(kind,'Gas');
path = 'sh_lib/Accumulators/';
initial = [0.004 0.002 0.004 0.003 0.005 0.001 0.001 0.003 0.0003 0.0032 0.0005 0.003 ...
    0.001 0.001 0.0006 0.0024 0.005 0.0001 0.0034 0.001];
flow = [0 0.002 -0.002 0 0 0.001 -0.0004 0 -0.00035 0.0005 0 0 0 0 0.0004 -0.0004 0];
amplitude = [0 0 0 0.005 -0.005 0 0 0.001 0 0 -0.00172 0.00178 0.004 -0.0033 0 0 0];
if gas
    path = [path 'Gas-Charged Accumulator'];
    state = 'liquid_volume';
else
    path = [path 'Spring-Loaded Accumulator'];
    state = 'fluid_volume';
    initial([10 12 19]) = initial([10 12 19]) + 0.0005;
end
params = {[state '_specify'],'on',[state '_priority'],'High',state,num(initial(k))};
if k == 17
    params = {};
elseif k >= 6
    params = [params {'capacity','0.004','pr_preload','5e5', ...
        'stiff_coeff','7e9','penetr_coeff','3e11'}];
    if gas
        params = [params {'dead_volume','0.0005','k_sh','1.25'}];
    else
        params = [params {'pr_max','2.1e6'}];
    end
end
if ismember(k,[13 14])
    params = [params {'pr_preload','1.1e6'}];
    if gas
        params = [params {'k_sh','1.0'}];
    end
end
PS = 'fl_lib/Physical Signals/Sources/';
H = 'fl_lib/Hydraulic/';
prop = {'density','870','viscosity_kin','2e-5','bulk','1.5e9','alpha','0','suppress_warning','true'};
if k >= 18
    pressure = [2e5 3.4e6 1.6e6];
    if gas
        pressure(2) = 14e6;
    end
    add_block([PS 'PS Constant'],[model '/q'],'constant',num(pressure(k-17)),'constant_unit','Pa');
elseif amplitude(k) == 0
    add_block([PS 'PS Constant'],[model '/q'],'constant',num(flow(k)),'constant_unit','m^3/s');
else
    add_block([PS 'PS Sine Wave'],[model '/q'],'amplitude',num(amplitude(k)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(flow(k)));
end
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {[H 'Hydraulic Sources/Hydraulic Flow Rate Source'],{},{'ref','n0'},{'R2','L1'},{'q'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'a','ref'},{'L1','R1'},{},3}
    {path,params,{'a'},{'R1'},{},[]}
    };
if k >= 18
    blocks{3} = {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','drive'},{'R2','L1'},{'q'},[]};
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'], ...
        {'resistance','1e9'},{'drive','n0'},{'L1','R1'},{},[]};
end
header = 't_s,q_m3_s,mdot_kg_s,p_Pa';
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','Pa');
end
