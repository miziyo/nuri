function simscape_lib_fluid_systems_hydraulic_fittings(output_folder, cases, types)
% 500j 구형 유압 이음 5종의 정적 유량과 압력차 반전을 확인한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:12;
end
if nargin < 3
    types = {'Local','Elbow','Sudden','Gradual','Bend'};
end
for entry = types
    kind = entry{1};
    for k = cases
        [model,header] = hydraulic_circuit(kind,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_hydraulic_fittings_%s_%02d.csv',kind,k);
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

function [model,header] = hydraulic_circuit(kind,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri500j_%s_%d_%d',kind,k,randi(1e9));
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
base = 'sh_lib/Local Hydraulic Resistances/';
params = {};
switch kind
    case 'Local'
        path = [base 'Local Resistance'];
        if k >= 5
            params = {'area','0.00017','kp_d','1.4','kp_r','2.75'};
        end
    case 'Elbow'
        path = [base 'Elbow'];
        if k == 5 || k == 7
            params = {'elbow_diam','0.015','elbow_angle','45'};
        elseif k == 6 || k == 8
            params = {'elbow_type','2','elbow_diam','0.01','elbow_angle','90'};
        elseif k >= 10
            params = {'elbow_type','2','elbow_diam','0.022','elbow_angle','37'};
        end
    case 'Sudden'
        path = [base 'Sudden Area Change'];
        if k >= 5
            params = {'small_diam','0.012','large_diam','0.032','kp_c','1.15'};
        end
    case 'Gradual'
        path = [base 'Gradual Area Change'];
        if k >= 5 && k <= 8
            params = {'small_diam','0.012','large_diam','0.032','kp_c','1.15','angle','76'};
        elseif k >= 10
            params = {'small_diam','0.016','large_diam','0.024','kp_c','0.83','angle','15'};
        end
    case 'Bend'
        path = [base 'Pipe Bend'];
        if k == 5 || k == 7
            params = {'bend_rad','0.03','pipe_diam','0.015','bend_angle','45','Re_cr','210'};
        elseif k == 6 || k == 8
            params = {'bend_rad','0.09','pipe_diam','0.02','bend_angle','105','roughness','5e-5'};
        elseif k >= 10
            params = {'bend_rad','0.08','pipe_diam','0.012','bend_angle','135','roughness','1e-5'};
        end
end
if ~strcmp(kind,'Bend')
    if ismember(k,[5,6,8,10,11])
        params = [params,{'lam_spec','2','Re_cr','210'}];
    elseif ismember(k,[7,12])
        params = [params,{'B_lam','0.985'}];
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
pressure = [H 'Hydraulic Sources/Hydraulic Pressure Source'];
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    {pressure,{},{'ref','n0'},{'R2','L1'},{'pa'},[]}
    {pressure,{},{'ref','b'},{'R2','L1'},{'pb'},[]}
    {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {path,params,{'a','b'},{'L1','R1'},{},[]}
    };
header = 't_s,q_m3_s,mdot_kg_s';
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'MinStepSizeMsg','error');
set_param([model '/y1_ps'],'Unit','m^3/s');
set_param([model '/y2_ps'],'Unit','kg/s');
end
