function simscape_lib_fluid_systems_simple_cylinders_h(output_folder, cases, types)
% 502o 유압 단동·복동 단순 실린더. 압력, 행정, 방향과 끝단 침투를 바꾼다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = [];
end
if nargin < 3
    types = {'Single','Double'};
end
for entry = types
    kind = entry{1};
    subset = cases;
    if isempty(subset)
        subset = 1:16;
    end
    for k = subset
        [model,header] = simple_circuit(kind,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(abs(data(end,1)-1)<1e-12,'Incomplete run at t = %.12g',data(end,1));
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_simple_cylinders_h_%s_%02d.csv',kind,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: min=%.12g max=%.12g\n',kind,k,min(data(:,2)),max(data(:,2)));
        clear closer cleanup
    end
end
end

function [model,header] = simple_circuit(kind,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri502o_%d_%d',k,randi(1e9));
new_system(model);
single = strcmp(kind,'Single');
path = ['sh_lib/Hydraulic Cylinders/' kind '-Acting Hydraulic Cylinder (Simple)'];
pa = [1e6 1e6 1e6 -2e4 1e6 1e6 2e6 2e6 0 0 0 0 1.2e6 1.2e6 0 0];
pb = [1e6 5e5 2e6 7e5 1e6 1e6 8e5 8e5 0 0 0 0 3e6 3e6 0 0];
velocity = [0 0.02 -0.02 0 0 0 0.04 -0.04 0.08 -0.08 0 0 0.04 -0.04 0.08 -0.08];
amplitude = [0 0 0 0 0.07 -0.07 0 0 0 0 0.23 -0.23 0 0 0 0];
initial = [0 .05 .05 0 .05 .05 .04 .04 .04 .04 .04 .04 0.04 0.04 0.04 0.04];
params = {'init_pos',num(initial(k))};
if k >= 7
    params = [params {'stroke','0.08','penetr_coeff','2000000'}];
    if single
        params = [params {'area','0.0013'}];
    else
        params = [params {'area_A','0.0013','area_B','0.0009'}];
    end
end
if k >= 13
    params = [params {'or','2'}];
end
PS = 'fl_lib/Physical Signals/Sources/';
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
prop = {'density','870','viscosity_kin','2e-5','bulk','1.5e9','alpha','0','suppress_warning','true'};
add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa(k)),'constant_unit','Pa');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb(k)),'constant_unit','Pa');
if amplitude(k) == 0
    add_block([PS 'PS Constant'],[model '/v'],'constant',num(velocity(k)),'constant_unit','m/s');
else
    add_block([PS 'PS Sine Wave'],[model '/v'],'amplitude',num(amplitude(k)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(velocity(k)));
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
meter = [H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'];
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {meter,{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {[ME 'Translational Elements/Mechanical Translational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')],{},{'s','gr'},{'L1','R2'},{'v'},[]}
    };
if single
    signals = 3;
    header = 't_s,q_A,mdot_A,force_N,displacement_m';
    blocks{end+1} = {path,params,{'a','r','gr'},{'L2','R1','L1'},{},4};
else
    signals = 5;
    header = 't_s,q_A,mdot_A,q_B,mdot_B,force_N';
    blocks{end+1} = {pressure,{},{'ref','other'},{'R2','L1'},{'pb'},[]};
    blocks{end+1} = {meter,{},{'other','b'},{'L1','R2'},{},[3 4]};
    blocks{end+1} = {path,params,{'a','b','r','gr'},{'L2','R2','R1','L1'},{},[]};
end
blocks{end+1} = {[ME 'Mechanical Sensors/Ideal Force Sensor'],{},{'s','r'},{'L1','R1'},{},signals};
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:(signals-1)/2
    set_param(sprintf('%s/y%d_ps',model,2*i-1),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,2*i),'Unit','kg/s');
end
set_param(sprintf('%s/y%d_ps',model,signals),'Unit','N');
if single
    set_param([model '/y4_ps'],'Unit','m');
end
end
