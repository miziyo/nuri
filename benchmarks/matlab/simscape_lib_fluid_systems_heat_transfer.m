function simscape_lib_fluid_systems_heat_transfer(output_folder,cases,types,diagnose_startup)
% 507a 두 유체의 온도와 열용량 유량을 독립 지정하고 각 측 열유량을 측정한다.
% 62·63번에서 네 번째 인수가 true이면 같은 회로의 초기 적분 간격과 오차를 출력한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:63;
end
if nargin < 3
    types = {'ntu','sd'};
end
if nargin < 4
    diagnose_startup = false;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
for k=cases
    for mode=types
        if k<=52 || strcmp(mode{1},'ntu')
            transfer(output_folder,mode{1},k,diagnose_startup);
        end
    end
end
end

function transfer(folder,style,case_id,diagnose_startup)
% 53~63번은 벽 열용량 과도 응답의 간격·적분 오차 대조다.
k = case_id;
if case_id>52
    transient = [29 32 40 41 42 43 44 43 44 43 44];
    k = transient(case_id-52);
end
[~,tag] = fileparts(tempname);
model = ['nuri507a_' tag];
cleanup = onCleanup(@() close_system(model,0));
new_system(model);
num = @(x) sprintf('%.17g',x);
L = 'fl_lib/Thermal/';
F = 'SimscapeFluids_lib/Heat Exchangers/Fundamental Components/';
PS = 'fl_lib/Physical Signals/Sources/';
E = 'fluids.heat_exchangers.enum.';
temperatures = [355 290];
if k==30
    temperatures = [290 355];
elseif k==31
    temperatures = [315 315];
end
if strcmp(style,'ntu')
    name = 'E-NTU Heat Transfer';
    params = {'heat_transfer_area_1','1.5','heat_transfer_area_2','0.9','R_wall','0.0004', ...
        'fouling_factor_1','0.0003','fouling_factor_2','0.00009'};
    units = {'W/K','W/(K*m^2)','W/K','W/(K*m^2)'};
    values = [220 600 480 750];
    if k<=10
        cap = [220 480;220 -480;-220 480;-220 -480;220 220;220 -220;480 220;1 480;0 480;220 0];
        values([1 3]) = cap(k,:);
    elseif k<=15
        params = [params,{'hex_type',[E 'FlowArrangement.ShellTube'],'shell_num',num(k-10)}];
        if k==15
            values(3)=220;
        end
    elseif k<=23
        choices = {'MixedMixed','UnmixedUnmixed','MixedUnmixed','UnmixedMixed'};
        choice = choices{mod(k-16,4)+1};
        params = [params,{'hex_type',[E 'FlowArrangement.Cross'],'cross_type',[E 'CrossFlowArrangement.' choice]}];
        if k>19
            values([1 3])=[480 220];
        end
    elseif k<=27
        params = [params,{'hex_type',[E 'FlowArrangement.Generic'],'NTU_TLU','[0.2 0.75 1.5 3]', ...
            'CR_TLU','[0 0.6 1]','eff_TLU','[.19 .17 .16;.53 .5 .45;.79 .65 .57;.94 .86 .73]'}];
        cap = [220 480;440 500;20 70;2500 2500];
        values([1 3]) = cap(k-23,:);
    elseif k==28
        values(2)=0;
    elseif k==29 || k==32
        params = [params,{'wall_thermal_mass','true','mass_wall','0.3','cp_wall','500'}];
    elseif k==33
        params = {};
    elseif k==34
        params = [params,{'min_heat_coeff_1','3.5','min_heat_coeff_2','7'}];
    elseif k==35
        params = [params,{'min_heat_coeff_1','10','min_heat_coeff_2','1.3'}];
        values(2)=-5;
    elseif k==36
        params = {'heat_transfer_area_1','2.5','heat_transfer_area_2','4','R_wall','0.05'};
    elseif k==37
        params = {'heat_transfer_area_1','2.5','heat_transfer_area_2','4','R_wall','0.0', ...
            'fouling_factor_1','0','fouling_factor_2','0'};
        values([1 3])=[-220 220];
    elseif k==38
        values = [-460 1.3 0.02 100];
    elseif k==39
        params = [params,{'hex_type',[E 'FlowArrangement.ShellTube'],'shell_num','2'}];
        values([1 3])=[-520 790];
    elseif k>=45
        small = [0.001 0.005 0.01 0.028125 0.04 0.05 0.05625 0.09];
        values(1) = small(k-44);
    elseif k>=40
        params = [params,{'wall_thermal_mass','true','mass_wall','0.12','cp_wall','940'}];
        if k==40
            values([1 3])=[510 190];
        elseif k==41
            values([1 3])=[310 -310];
        elseif k==42
            values([1 3])=[0 0];
        elseif k==43
            values([1 3])=[260 0];
        elseif k==44
            values([1 3])=[0 390];
        end
    end
else
    name = 'Specific Dissipation Heat Transfer';
    params = {'mdot1_TLU','[0.1 0.4 0.8 1.2]','mdot2_TLU','[0.2 0.5 1]', ...
        'SD_TLU','[15 19 21;25 29 31;35 50 65;39 64 76]','SD_TLU_unit','W/K'};
    units = {'J/(kg*K)','kg/s','J/(kg*K)','kg/s'};
    values = [1000 0.6 2000 0.75];
    if k<=12
        first = [0.1 0.4 0.8 1.2];
        second = [0.2 0.5 1];
        values(2) = first(floor((k-1)/3)+1);
        values(4) = second(mod(k-1,3)+1);
    elseif k<=29
        flows = [0.6 0.75;0.28 0.31;-0.52 0.91;0.51 -0.91;-0.52 -0.91;0.05 0.6;1.6 1.5;0.7 0.13; ...
            0.003 0.88;0.6 0.0005;0 0.5;0.35 0;0 0;0.45 0.43;0.8 0.5;0.4 0.1;1.01 0.27];
        values([2 4]) = flows(k-12,:);
        if k==26
            values(1)=20;
        elseif k==27
            values(3)=18;
        end
    elseif k>=45
        small = [0.001 0.005 0.01 0.028125 0.04 0.05 0.05625 0.09];
        values(2) = small(k-44);
    elseif k>=33
        rates = [0.31 0.215;0.09 1.3;1.7 -0.4;0.25 0.91;-0.001 -0.002;0.26 0.32;0.55 0.76;0.27 0.42; ...
            0.424 0.76;0.815 0.44;0.001 0;0.05 0.2];
        values([2 4]) = rates(k-32,:);
        if k>=38
            params = [params,{'mdot_threshold','0.02'}];
        end
    end
end
for j=1:4
    if j==2 && k==32
        add_block([PS 'PS Sine Wave'],[model '/u2'],'bias',num(values(2)),'bias_unit',units{2}, ...
            'amplitude',num(values(2)*0.3),'amplitude_unit',units{2},'frequency_SI','1','frequency_SI_unit','Hz','phase','0');
    else
        add_block([PS 'PS Constant'],[model '/u' num2str(j)],'constant',num(values(j)),'constant_unit',units{j});
    end
end
sensor = [L 'Thermal Sensors/Heat Flow Rate Sensor'];
source = [L 'Thermal Sources/Temperature Source'];
blocks = {
    {source,{'temperature',num(temperatures(1)),'temperature_unit','K'},{'n0'},{'L1'},{},[]}
    {source,{'temperature',num(temperatures(2)),'temperature_unit','K'},{'in2'},{'L1'},{},[]}
    {sensor,{},{'n0','h1'},{'L1','R2'},{},1}
    {sensor,{},{'in2','h2'},{'L1','R2'},{},2}
    {[F name],params,{'h1','h2'},{'L1','R1'},{'u1','u2','u3','u4'},[]}
    };
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:2
    set_param(sprintf('%s/y%d_ps',model,i),'Unit','W');
end
if case_id>=62
    % 일관성 상대 허용치의 곱 1e-10 × 0.001 = 1e-13 × 1을 유지한다.
    set_param([model '/Solver'],'ConsistencyTolFactor','1');
    set_param(model,'MinStepSizeMsg','error','Solver','ode15s','RelTol','1e-13','AbsTol','1e-13','MaxStep','0.0001');
elseif case_id>59
    set_param(model,'MinStepSizeMsg','error','Solver','ode23t','RelTol','1e-10','AbsTol','1e-13','MaxStep','0.00005');
elseif case_id>52
    set_param(model,'MinStepSizeMsg','error','Solver','ode15s','RelTol','1e-10','AbsTol','1e-13','MaxStep','0.0001');
else
    set_param(model,'MinStepSizeMsg','error','Solver','ode23t');
end
out = sim(model,'TimeOut',35);
data = [out.tout(:),out.yout];
assert(isequal(size(data),[101,3]) && all(isfinite(data),'all'));
fprintf('%s %d q=[%.15g, %.15g] end=[%.15g, %.15g]\n',style,case_id,data(1,2),data(1,3),data(end,2),data(end,3));
file = sprintf('simscape_lib_fluid_systems_heat_transfer_%s_%02d.csv',style,case_id);
fid = fopen(fullfile(folder,file),'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'t_s,Q_1_W,Q_2_W\n');
fprintf(fid,'%.17e,%.17e,%.17e\n',data');
if diagnose_startup && case_id>=62
    startup_error(model,case_id);
end
end

function startup_error(model,case_id)
% 한쪽 유량이 0인 회로의 열유량은 Q(0) exp(-t/τ)로 감쇠한다.
% 각 회로의 첫 표본으로 정규화하여 초기값과 적분 오차를 분리한다.
side = case_id-61;
rates = [260 390];
conductances = [1/(1/900+0.0002) 1/(1/675+0.0001)];
rate = rates(side);
decay = rate*(1-exp(-conductances(side)/(rate+0.05625)))/56.4;
set_param(model,'OutputOption','RefineOutputTimes','Refine','1','StopTime','0.01');
steps = [1e-4 5e-5 2.5e-5 1e-4 1e-4];
tolerances = {'1e-10','1e-10','1e-10','1e-10','1e-13'};
factors = {'0.001','0.001','0.001','1','1'};
errors = zeros(size(steps));
for j=1:numel(steps)
    set_param(model,'MaxStep',sprintf('%.12g',steps(j)),'RelTol',tolerances{j});
    set_param([model '/Solver'],'ConsistencyTolFactor',factors{j});
    out = sim(model,'TimeOut',35);
    t = out.tout(:);
    signal = out.yout(:,side);
    relative = abs(signal/signal(1)-exp(-decay*t));
    [peak,peak_index] = max(relative);
    errors(j) = relative(2);
    fprintf('case=%d rel=%s factor=%s first_s=%.9g first_err=%.6g peak_s=%.9g peak=%.6g end_err=%.6g\n', ...
        case_id,tolerances{j},factors{j},t(2),errors(j),t(peak_index),peak,relative(end));
    if j<=3
        assert(abs(t(2)-steps(j))<1e-12);
    end
end
% 첫 한 걸음의 국소 오차 차수다. 1초 구간의 전역 차수와 다르다.
orders = log2(errors(1:2)./errors(2:3));
fprintf('case=%d first_step_orders=%.5g %.5g\n',case_id,orders);
end
