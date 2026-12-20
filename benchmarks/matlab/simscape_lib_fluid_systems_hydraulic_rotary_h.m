function simscape_lib_fluid_systems_hydraulic_rotary_h(output_folder, cases, types)
% 502q 압축성 회전 작동기. 각속도와 챔버 압력차를 독립적으로 바꾼다.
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
        subset = 1:(20 + strcmp(kind,'Double'));
    end
    for k = subset
        stop = 1;
        setup = k;
        if k == 21
            % 1번과 같은 회로에서 최초 10 ms를 0.1 ms 간격으로 다시 기록한다.
            setup = 1;
            stop = 0.01;
        end
        [model,header] = rotary_circuit(kind,setup);
        cleanup = onCleanup(@() close_system(model,0));
        if k == 21
            set_param(model,'StopTime','0.01','OutputTimes','linspace(0,0.01,101)','MaxStep','0.0001');
        end
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(abs(data(end,1)-stop)<1e-12,'Incomplete run at t = %.12g',data(end,1));
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_hydraulic_rotary_h_%s_%02d.csv',kind,k);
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

function [model,header] = rotary_circuit(kind,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri502q_%d_%d',k,randi(1e9));
new_system(model);
single = strcmp(kind,'Single');
path = ['sh_lib/Hydraulic Cylinders/' kind '-Acting Rotary Actuator'];
pa = [1e6 1e6 1e6 2e6 1e6 1e6 2e6 2e6 1e6 1e6 1e6 1e6 1.2e6 1.2e6 1e6 1e6 2e6 2e6 3e6 3e6];
pb = [1e6 5e5 2e6 7e5 1e6 1e6 8e5 8e5 1e6 1e6 1e6 1e6 3e6 3e6 1e6 1e6 1.5e6 1.5e6 1.9e6 1.9e6];
velocity = [0 0.5 -0.5 0 0 0 0.8 -0.8 1.6 -1.6 0 0 0.8 -0.8 1.6 -1.6 0.2 0.2 0 0];
amplitude = [0 0 0 0 2 -2 0 0 0 0 4 -4 0 0 0 0 0 0 0.7 0.7];
initial = [0 1 1 0 1 1 0.9 0.9 0.9 0.9 0.9 0.9 0.9 0.9 0.9 0.9 0.5 0.5 0.65 0.65];
params = {'init_ang',num(initial(k))};
if k >= 7
    params = [params {'stroke','1.8','stiff','5000','damp','12','transition','0.005', ...
        'displ','5.5e-5','leak_coeff','3e-12'}];
    if single
        params = [params {'dead_vol','8e-5'}];
    else
        params = [params {'dead_vol_A','8e-5','dead_vol_B','6e-5'}];
    end
end
if k >= 13 && k <= 16
    params = [params {'or','2'}];
end
if k >= 17
    params = [params {'k_sh','1.25'}];
end
PS = 'fl_lib/Physical Signals/Sources/';
H = 'fl_lib/Hydraulic/';
ME = 'fl_lib/Mechanical/';
prop = {'density','870','viscosity_kin','2e-5','bulk','1.5e9','alpha','0','suppress_warning','true'};
if ismember(k,[18 20])
    prop{8} = '0.005';
end
add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa(k)),'constant_unit','Pa');
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb(k)),'constant_unit','Pa');
if amplitude(k) == 0
    add_block([PS 'PS Constant'],[model '/v'],'constant',num(velocity(k)),'constant_unit','rad/s');
else
    add_block([PS 'PS Sine Wave'],[model '/v'],'amplitude',num(amplitude(k)), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz','bias',num(velocity(k)));
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
meter = [H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'];
resistance = [H 'Hydraulic Elements/Linear Hydraulic Resistance'];
loss = {'resistance','2e9'};
if k >= 17
    loss{2} = '3e10';
end
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {resistance,loss,{'n0','inlet'},{'L1','R1'},{},[]}
    {meter,{},{'inlet','a'},{'L1','R2'},{},[1 2]}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'s','gr'},{'L1','R2'},{'v'},[]}
    };
if single
    signals = 3;
    header = 't_s,q_A,mdot_A,torque_N_m';
    blocks{end+1} = {path,params,{'a','r'},{'L1','R1'},{},[]};
else
    signals = 5;
    header = 't_s,q_A,mdot_A,q_B,mdot_B,torque_N_m';
    blocks{end+1} = {pressure,{},{'ref','other'},{'R2','L1'},{'pb'},[]};
    blocks{end+1} = {resistance,loss,{'other','outlet'},{'L1','R1'},{},[]};
    blocks{end+1} = {meter,{},{'outlet','b'},{'L1','R2'},{},[3 4]};
    blocks{end+1} = {path,params,{'a','b','r'},{'L1','L2','R1'},{},[]};
end
blocks{end+1} = {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'s','r'},{'L1','R1'},{},signals};
nuri_lib_fluid_systems_wire(model,blocks);
for i = 1:(signals-1)/2
    set_param(sprintf('%s/y%d_ps',model,2*i-1),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,2*i),'Unit','kg/s');
end
set_param(sprintf('%s/y%d_ps',model,signals),'Unit','N*m');
end
