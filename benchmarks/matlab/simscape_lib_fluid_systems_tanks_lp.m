function simscape_lib_fluid_systems_tanks_lp(output_folder,cases)
% 504f 저압 탱크의 액면 높이, 체적, 수두 및 접속관 손실.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:62;
end
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
for k = cases
    run_tank(output_folder,k);
end
end

function run_tank(folder,k)
[~,tag] = fileparts(tempname);
model = ['nuri504f_' tag];
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
num = @(x) sprintf('%.17g',x);
H = 'fl_lib/Hydraulic/';
PS = 'fl_lib/Physical Signals/Sources/';
variable = k > 24;
i = k - 24*variable;
rho = 870;
nu = 2e-5;
params = {};
q = [0 0.001 -0.001 1e-9 1e-7 1e-6 5e-6 1e-5 2e-5 4e-5 -1e-5 3e-4 0 0 0 -0.0002 0 0 0 0 0 0 0 0 0 0 0 0 0 0];
amp = [zeros(1,12) 1e-3 1e-5 2e-3 3e-4 1e-3 1e-3 1e-3 1e-3 zeros(1,4) 0.01 1e-3 0.003 0.02 0 0];
if variable
    block = 'sh_lib/Low-Pressure Blocks/Tank';
else
    block = 'sh_lib/Low-Pressure Blocks/Constant Head Tank';
end
if i >= 31
    start = [0.0004 0.0008 0.0001 0.001 0.02 0.001 0.02 0.006];
    bias = [0 0 0.001 -0.0008 -0.001 0.001 0.001 -0.0002];
    q(i) = bias(i-30);
    amp(i) = 0;
    params = {'press','3e5','volume_specify','on','volume_priority','High', ...
        'volume',num(start(i-30)),'volume_unit','m^3'};
    if i >= 35
        params = [params,{'level_spec','2','fluid_level_tab','[0 0.05 0.15]', ...
            'fluid_volume_tab','[0 0.006 0.012]'}];
        if i >= 37
            params = [params,{'extrap_method','2'}];
        end
    end
elseif i >= 15
    params = {'press','3e5','pipe_diam','0.012','loss_coeff','2.5','volume_specify','on', ...
        'volume_priority','High','volume','0.008','volume_unit','m^3'};
    if variable
        params = [params,{'tank_area','0.4'}];
    else
        params = [params,{'fluid_level','0.35'}];
    end
    if i == 16
        params = [params {'loss_coeff','0.2'}];
    elseif i == 17
        rho = 980;
    elseif i == 18
        nu = 5e-5;
    elseif i == 19
        params = [params {'g','3.72'}];
    elseif i == 20
        params = [params {'pipe_diam','0.03'}];
    elseif i >= 25
        params = [params {'level_spec','2','volume','0.02','volume_unit','m^3'}];
        if i >= 27
            params = [params {'fluid_level_tab','[0 0.02 0.12 0.15 0.4]', ...
                'fluid_volume_tab','[0 0.012 0.021 0.024 0.06]'}];
        end
    end
end
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
drive = ismember(i,[21:24 29 30]);
if drive
    p = [1e6 0 3e5 300050 0 0 0 0 5e5 1e5];
    add_block([PS 'PS Constant'],[model '/q1'],'constant',num(p(i-20)),'constant_unit','Pa');
elseif amp(i) == 0
    add_block([PS 'PS Constant'],[model '/q1'],'constant',num(q(i)),'constant_unit','m^3/s');
else
    add_block([PS 'PS Sine Wave'],[model '/q1'],'amplitude',num(amp(i)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(q(i)));
end
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {[H 'Hydraulic Sources/Hydraulic Flow Rate Source'],{},{'ref','n0'},{'R2','L1'},{'q1'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {[H 'Hydraulic Sensors/Hydraulic Pressure Sensor'],{},{'a','ref'},{'L1','R1'},{},3}
    {block,params,{'a'},{'R2'},{},4}
    };
if drive
    blocks{3} = {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref','drive'},{'R2','L1'},{'q1'},[]};
    blocks{end+1} = {[H 'Hydraulic Elements/Linear Hydraulic Resistance'], ...
        {'resistance','5e8'},{'drive','n0'},{'L1','R1'},{},[]};
end
header = 't_s,q_m3_s,mdot_kg_s,p_Pa,volume_m3';
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
set_param([model '/y3_ps'],'Unit','Pa');
set_param([model '/y4_ps'],'Unit','m^3');
out = sim(model,'TimeOut',60);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
file = sprintf('simscape_lib_fluid_systems_tanks_lp_%02d.csv',k);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
fprintf(fid,fmt,data');
fprintf('%d q %.12g p %.12g %.12g V %.12g %.12g\n',k,data(26,2),data([1 26],4),data([1 end],5));
end
