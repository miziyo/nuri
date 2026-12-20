function simscape_lib_fluid_systems_swash_plate(output_folder, cases, families)
% 503i 사판의 세 기계 포트에서 힘, 속도, 토크와 각도 센서를 비교한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:10;
end
if nargin < 3
    families = {'IL','H'};
end
for entry = families
    domain = entry{1};
    for k = cases
        [model,header] = swash_circuit(domain,k);
        cleanup = onCleanup(@() close_system(model,0));
        out = sim(model,'TimeOut',90);
        data = [out.tout(:),out.yout];
        assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
        file = sprintf('simscape_lib_fluid_systems_swash_plate_%s_%02d.csv',domain,k);
        fid = fopen(fullfile(output_folder,file),'w');
        assert(fid >= 0);
        closer = onCleanup(@() fclose(fid));
        fprintf(fid,'%s\n',header);
        fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
        fprintf(fid,fmt,data');
        fprintf('%s %d: F=%.10g, torque=%.10g, v=%.10g\n',domain,k,data(1,2),data(1,3),data(1,4));
        clear closer cleanup
    end
end
end

function [model,header] = swash_circuit(domain,k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
ME = 'fl_lib/Mechanical/';
PS = 'fl_lib/Physical Signals/Sources/';
model = sprintf('nuri503i_%s_%d_%d',domain,k,randi(1e9));
new_system(model);
speed = 5.3;
velocity = 0.0015;
force = 150;
phase = 0.4;
position = 0.009;
friction = 50;
offset = 0;
pitch = 0.05;
arm = 0.065;
if k == 2
    speed = -14.1;
    velocity = -0.011;
    force = -220;
    phase = 1.3;
    position = -0.012;
elseif k == 3
    velocity = 0;
    speed = 28.7;
    position = 0;
    phase = 0;
elseif k == 4
    speed = 0;
    force = 310;
    offset = 0.003;
    phase = 2.2;
    velocity = 0.013;
elseif k == 5
    speed = -20.5;
    position = -0.004;
    velocity = 0;
    force = 0;
    phase = 0.12;
    friction = 9.2;
elseif k == 6
    phase = 0.75;
    velocity = -0.004;
    friction = 2;
    pitch = 0.033;
    arm = 0.085;
    offset = 0.006;
elseif k == 7
    speed = 24.3;
    phase = 0.3;
elseif k == 8
    speed = -8.3;
    position = -0.005;
    phase = 0.26;
    offset = 0.011;
elseif k == 9
    phase = 0.62;
    position = 0;
    velocity = 0.017;
    offset = 0.008;
    friction = 3.5;
elseif k == 10
    velocity = 0;
    speed = 0;
    position = 0.002;
    phase = 0.58;
end
if strcmp(domain,'H')
    path = 'sh_lib/Pumps and Motors/Swash Plate';
    params = {'act_arm',num(arm),'pitch_rad',num(pitch),'h_off',num(offset), ...
        'mu_visc',num(friction),'phase_angle',num(phase),'act_init_disp',num(position)};
else
    path = 'SimscapeFluids_lib/Isothermal Liquid/Pumps & Motors/Auxiliary Components/Swash Plate';
    params = {'actuator_arm',num(arm),'pitch_radius',num(pitch),'h_offset',num(offset), ...
        'mu_visc',num(friction),'rotor_angle_specify','on','rotor_angle',num(phase), ...
        'actuator_displacement_specify','on','actuator_displacement',num(position)};
end
if k == 7 || k == 8
    wave(PS,model,'velocity',0.018,0.002);
else
    add_block([PS 'PS Constant'],[model '/velocity'],'constant',num(velocity),'constant_unit','m/s');
end
if k == 8 || k == 9
    wave(PS,model,'omega',18.3,1.6);
else
    add_block([PS 'PS Constant'],[model '/omega'],'constant',num(speed),'constant_unit','rad/s');
end
if k == 6 || k == 9
    wave(PS,model,'force',230,65);
else
    add_block([PS 'PS Constant'],[model '/force'],'constant',num(force),'constant_unit','N');
end
blocks = {
    {[ME 'Translational Elements/Mechanical Translational Reference'],{},{'gt'},{'L1'},{},[]}
    {[ME 'Rotational Elements/Mechanical Rotational Reference'],{},{'gr'},{'L1'},{},[]}
    {[ME 'Mechanical Sources/Ideal Translational Velocity Source'],{},{'n0','gt'},{'L1','R2'},{'velocity'},[]}
    {[ME 'Mechanical Sources/Ideal Angular Velocity Source'],{},{'shaft','gr'},{'L1','R2'},{'omega'},[]}
    {[ME 'Mechanical Sources/Ideal Force Source'],{},{'p','gt'},{'L1','R2'},{'force'},[]}
    {[ME 'Mechanical Sensors/Ideal Force Sensor'],{},{'n0','a'},{'L1','R1'},{},1}
    {[ME 'Mechanical Sensors/Ideal Torque Sensor'],{},{'shaft','s'},{'L1','R1'},{},2}
    {[ME 'Mechanical Sensors/Ideal Translational Motion Sensor'],{},{'p','gt'},{'L1','R1'},{},[3 4]}
    {path,params,{'a','p','s'},{'L1','L2','R1'},{},[]}
    {'sh_lib/Pumps and Motors/Angle Sensor',{'phase_angle',num(phase)},{'s'},{'L1'},{},5}
    };
header = 't_s,force_A_N,torque_S_N_m,velocity_P_m_s,travel_P_m,angle_rad';
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y5_ps'],'Unit','rad');
set_param(model,'Solver','ode15s','MinStepSizeMsg','error','MaxStep','0.001','RelTol','1e-11','AbsTol','1e-14');
end

function wave(PS,model,name,amplitude,bias)
add_block([PS 'PS Sine Wave'],[model '/' name],'bias',num2str(bias,17),'amplitude',num2str(amplitude,17), ...
    'phase','0','frequency_SI','1','frequency_SI_unit','Hz');
end
