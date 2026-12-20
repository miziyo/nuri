function simscape_lib_fluid_systems_resistive_pipe_lp(output_folder, cases, types)
% 501e 저압 저항관의 높이 차, 비원형 단면과 양방향 마찰 손실을 검사한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:16;
end
if nargin < 3
    types = {'Fixed','Variable'};
end
for entry = types
    kind = entry{1};
    for k = cases
        [model,header] = pipe_circuit(kind,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_resistive_pipe_lp_%s_%02d.csv',kind,k);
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

function [model,header] = pipe_circuit(kind,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri501e_%s_%d_%d',kind,k,randi(1e9));
new_system(model);
pa = 3e6;
pb = 1e6;
amplitude = 0;
rho = 870;
nu = 2e-5;
if k == 2
    pa = 1e6;
    pb = 3e6;
elseif k == 3
    pa = 1e6 + 0.5;
elseif k == 4
    pa = 1e6;
    amplitude = 35000;
elseif k == 5
    pa = 1.006e6;
    amplitude = 18000;
elseif k == 6
    pa = 1.02e6;
    rho = 810;
    nu = 6e-5;
elseif k == 7
    pa = 2.5e5;
    pb = 1.8e6;
elseif k == 8
    pa = 1e6 - 2;
elseif k == 9
    pa = pb;
elseif k == 10
    pa = 1e6 + 4200;
    amplitude = 2500;
elseif k == 11
    pa = 1e6 - 6500;
    amplitude = 4900;
elseif k == 12
    pa = 4.8e6;
    pb = 4.79e6;
    amplitude = 75000;
end
path = 'sh_lib/Low-Pressure Blocks/Resistive Pipe LP';
params = {};
inputs = {};
ports = {'L1','R1'};
za = 0;
zb = 0;
if k == 5 || k == 6
    za = 0.4;
    zb = 1.2;
elseif k == 7 || k == 8
    za = 1.5;
    zb = -0.25;
elseif k >= 10
    params = {'length','2.4','length_ad','0.3','roughness','2e-5','Re_lam','1600','Re_turb','3600'};
    if k == 10 || k == 11 || k == 15
        params = [params,{'cs_type','2','area','0.00023','D_h','0.014','s_factor','78'}];
    else
        params = [params,{'d_in','0.015'}];
    end
    if k == 12
        za = 0.12;
        zb = 0.95;
    elseif k == 13
        za = 1.0;
        zb = 1.0;
        pa = pb;
    elseif k == 14
        za = 0.1;
        zb = 1.1;
        pa = pb;
    elseif k == 15
        pa = pb + 25e3;
        amplitude = 35e3;
        za = 0.1;
        zb = 0.4;
    elseif k == 16
        pa = pb;
        amplitude = 120e3;
        params = [params,{'g','3.71'}];
        za = 0.5;
        zb = -0.5;
    end
end
PS = 'fl_lib/Physical Signals/Sources/';
H = 'fl_lib/Hydraulic/';
prop = {'density',num(rho),'viscosity_kin',num(nu),'bulk','1.5e9','alpha','0','suppress_warning','true'};
if amplitude == 0
    add_block([PS 'PS Constant'],[model '/pa'],'constant',num(pa),'constant_unit','Pa');
else
    add_block([PS 'PS Sine Wave'],[model '/pa'],'bias',num(pa),'amplitude',num(amplitude), ...
        'phase','0','frequency_SI','1','frequency_SI_unit','Hz');
end
add_block([PS 'PS Constant'],[model '/pb'],'constant',num(pb),'constant_unit','Pa');
if strcmp(kind,'Variable')
    path = [path ' with Variable Elevation'];
    inputs = {'za','zb'};
    ports = {'L2','R2'};
    if k >= 13
        add_block([PS 'PS Sine Wave'],[model '/za'],'bias',num(za),'amplitude','0.35', ...
            'phase','0','frequency_SI','1','frequency_SI_unit','Hz');
        add_block([PS 'PS Sine Wave'],[model '/zb'],'bias',num(zb),'amplitude','0.6', ...
            'phase','0','frequency_SI','2','frequency_SI_unit','Hz');
    else
        add_block([PS 'PS Constant'],[model '/za'],'constant',num(za),'constant_unit','m');
        add_block([PS 'PS Constant'],[model '/zb'],'constant',num(zb),'constant_unit','m');
    end
else
    params = [params,{'elevation_A',num(za),'elevation_B',num(zb)}];
end
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {pressure,{},{'ref','b'},{'R2','L1'},{'pb'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {path,params,{'a','b'},ports,inputs,[]}
    };
header = 't_s,q_m3_s,mdot_kg_s';
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'Solver','ode14x','FixedStep','0.01','OutputOption','RefineOutputTimes','Refine','1');
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
end
