function simscape_lib_fluid_systems_cylinder_aux_h(output_folder, cases, types)
% 502n 유압 실린더 마찰과 쿠션. 양쪽 유량과 로드 힘을 각각 측정한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = [];
end
if nargin < 3
    types = {'Friction','Cushion'};
end
for entry = types
    kind = entry{1};
    subset = cases;
    if isempty(subset)
        subset = 1:(16 + 4*strcmp(kind,'Cushion'));
    end
    for k = subset
        [model,header] = aux_circuit(kind,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',60);
        data = [out.tout(:),out.yout];
        assert(abs(data(end,1)-1)<1e-12,'Incomplete run at t = %.12g',data(end,1));
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_cylinder_aux_h_%s_%02d.csv',kind,k);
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

function [model,header] = aux_circuit(kind,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri502n_%d_%d',k,randi(1e9));
new_system(model);
params = {};
path = 'sh_lib/Hydraulic Cylinders/';
if strcmp(kind,'Friction')
    path = [path 'Cylinder Friction'];
    ports = {'L1','R1','R2','L2'};
    pa = [3e6 3e6 3e6 3e6 3e6 3e6 3e6 3e6 0 0 -4e4 4e5 2e6 2e6 2e6 2e6];
    pb = [2e6 2e6 2e6 2e6 2e6 2e6 2e6 2e6 0 1e6 7e5 -2e4 1e6 1e6 1e6 1e6];
    velocity = [0 0.1 -0.2 1e-5 -1e-4 1.05e-4 0 0 0.03 0.03 0.03 -0.03 0 0 0.1 -0.2];
    amplitude = [0 0 0 0 0 0 0.2 2e-4 0 0 0 0 0.3 0.003 0.04 0];
    if k >= 8
        params = {'frc_preload','13','fr_coef','3e-6','frc_brkwy_coef','1.4', ...
            'visc_coef','45','trans_coef','14','vel_thr','0.001'};
    end
else
    path = [path 'Cylinder Cushion'];
    ports = {'L2','R2','R1','L1'};
    pa = [1e6 1.025e6 1.1e6 1.25e6 1e6 1e6 1.1e6 1.1e6 1e6 1e6 1e6 1e6 1.1e6 1.2e6 1e6 1e6 1e6 1.08e6 1.001e6 1e6];
    pb = [1e6 1e6 1e6 1e6 1.1e6 1.1e6 1e6 1e6 1e6 1e6 1e6+1 1.2e6 1e6 1e6 1.2e6 1.2e6 1.08e6 1e6 1e6 1.001e6];
    velocity = [0 0 0 0 0 0.02 0.02 -0.02 0.02 -0.02 0 0 0 0 0.01 -0.01 0.03 0.03 -0.02 0.03];
    amplitude = zeros(1,20);
    if ismember(k,[8,10,12])
        params = {'piston_init_pos','0.02'};
    elseif k >= 17
        params = {'opening','[0 10 20]','area','[0.01 0.015 0.04]', ...
            'var_orif_leak','2e-7','check_leak_area','3e-8', ...
            'orifice_Re','140','check_Re','160','var_orif_Re','120'};
    elseif k >= 13
        params = {'piston_init_pos','-0.01','piston_area','0.0002','orient','2', ...
            'orifice_area','2e-6','orifice_C_d','0.64','orifice_Re','160', ...
            'check_area','0.00016','check_cr_pr','30000','check_op_pr','180000','check_C_d','0.67', ...
            'var_orif_C_d','0.63','var_orif_Re','80'};
    end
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
    {pressure,{},{'ref','other'},{'R2','L1'},{'pb'},[]}
    {meter,{},{'n0','a'},{'L1','R2'},{},[1 2]}
    {meter,{},{'other','b'},{'L1','R2'},{},[3 4]}
    {[ME 'Translational Elements/Mechanical Translational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME sprintf('Mechanical Sources/Ideal Translational\nVelocity Source')],{},{'s','gr'},{'L1','R2'},{'v'},[]}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'],{},{'s','r'},{'L1','R1'},{},5}
    {path,params,{'a','b','r','gr'},ports,{},[]}
    };
header = 't_s,q_A,mdot_A,q_B,mdot_B,force_N';
nuri_lib_fluid_systems_wire(model,blocks);
set_param(model,'Solver','ode14x','FixedStep','0.01','OutputOption','RefineOutputTimes','Refine','1');
for i = 1:2
    set_param(sprintf('%s/y%d_ps',model,2*i-1),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,2*i),'Unit','kg/s');
end
set_param([model '/y5_ps'],'Unit','N');
end
