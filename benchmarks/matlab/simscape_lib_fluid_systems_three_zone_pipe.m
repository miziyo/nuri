function simscape_lib_fluid_systems_three_zone_pipe(output_folder,cases)
% 512a 양쪽 유량을 고정한 2상 유체 관의 가열·냉각. 유체 기준표는 059g1과 같다.
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..','data');
end
if nargin < 2
    cases=1:12;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
% 'moving'은 기준 파일을 덮어쓰지 않고 고유량 자료 세 개를 별도로 생성한다.
if isequal(cases, 'moving')
    moving_boundary(output_folder);
    return
end
for k=cases
    [model,header] = build_case(k);
    cleanup=onCleanup(@() close_system(model,0));
    set_param(model,'SimscapeLogType','all','SimscapeLogName','simlog');
    out=sim(model,'TimeOut',80);
    data = read_ports(out,header);
    file = sprintf('simscape_lib_fluid_systems_three_zone_pipe_%02d.csv',k);
    fid = fopen(fullfile(output_folder,file),'w');
    assert(fid >= 0);
    closer = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',header);
    fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
    fprintf(fid,fmt,data');
    fprintf('3Z %d: p=%g T=%g Q=%g Z=%g,%g,%g\n',k,data(end,2:3),data(end,5:8));
    clear closer
    node=out.simlog.b9;
    source = [node.p.series.time,node.p.series.values('Pa'),node.u_in.series.values('J/kg'),...
        node.u_out.series.values('J/kg'),node.Q_H.series.values('W'),node.z_liq.series.values,...
        node.z_mix.series.values,node.z_vap.series.values,node.T_in.series.values,node.T_out.series.values];
    assert(all(isfinite(source),'all'));
    file = sprintf('simscape_lib_fluid_systems_three_zone_state_%02d.csv',k);
    fid = fopen(fullfile(output_folder,file),'w');
    assert(fid>=0);
    closer=onCleanup(@() fclose(fid));
    fprintf(fid,'t_s,p_Pa,u_in_J_kg,u_out_J_kg,Q_H_W,z_L,z_M,z_V,T_in_K,T_out_K\n');
    fprintf(fid,[repmat('%.17e,',1,size(source,2)-1) '%.17e\n'],source');
    clear closer cleanup
end
end
function [model,header]=build_case(k)
model=sprintf('pipe512a_%d_%d',k,randi(1e9));
new_system(model);
L='fl_lib/Two-Phase Fluid/';
num = @(value) num2str(value,17);
area='0.01';p=2e5;
% 과냉 액체, 과열 증기, 포화 혼합물. 유량 부호로 반대쪽을 선택한다.
initial=[320 320 500 500 0.25 0.65 340 0.35 320 500 320 500];
external=[390 295 410 590 430 380 375 417 530 320 530 320];
rates=[0.1 -0.01 0.006 -0.008 0.03 -0.02 0.2 0.01 0.005 0.005 0.001 0.001];
T=initial(k);TH=external(k);flow=rates(k);
add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/flow'],'constant',num(flow),'constant_unit','kg/s');
table = two_phase_basic_models('P1');
fixed = {'pressure_spec','foundation.enum.ReservoirPressureSpec2P.Specified','pressure_atmospheric','false', ...
    'reservoir_pressure',num(p),'reservoir_pressure_unit','Pa','area_A',area, ...
    'energy_spec','foundation.enum.ReservoirEnergySpec2P.Temperature','reservoir_temperature',num(T),'reservoir_temperature_unit','K'};
params={'p_init',num(p),'p_init_unit','Pa','T_init',num(T)};

if T < 1
    fixed=[fixed(1:8),{'energy_spec','foundation.enum.ReservoirEnergySpec2P.Quality','reservoir_quality',num(T)}];
    params={'p_init',num(p),'p_init_unit','Pa','energy_spec','foundation.enum.energy_spec.quality','x_init',num(T)};
end
if k==9 || k==10
    params={'p_init',num(p),'p_init_unit','Pa','energy_spec','foundation.enum.energy_spec.quality','x_init','0.5'};
elseif k==11 || k==12
    params={'p_init',num(p),'p_init_unit','Pa','T_init',num(820-T)};
end
if k==7 || k==8
    params=[params,{'hc_ext','210','fin_ratio_ext','3','eta_fin_ext','0.7','fin_ratio_int','1','eta_fin_int','0.6'}];
end
pump={'area_A',area,'area_B',area,'power_spec','foundation.enum.power_spec.none'};
blocks={
    {[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]}
    {[L 'Elements/Reservoir (2P)'],fixed,{'n0'},{'L1'},{},[]}
    {[L 'Elements/Reservoir (2P)'],fixed,{'sink'},{'L1'},{},[]}
    {[L 'Sources/Flow Rate Source (2P)'],pump,{'n0','in'},{'L1','R1'},{'flow'},[]}
    {[L 'Sources/Flow Rate Source (2P)'],pump,{'out','sink'},{'L1','R1'},{'flow'},[]}
    {'fl_lib/Thermal/Thermal Sources/Temperature Source',{'temperature',num(TH)},{'external'},{'L1'},{},[]}
    {[L 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'],{'temperature','true','internal_energy','true'},{'out'},{'L1'},{},[1 2 3]}
    {'fl_lib/Thermal/Thermal Sensors/Heat Flow Rate Sensor',{},{'external','wall'},{'L1','R2'},{},4}
    {'SimscapeFluids_lib/Two-Phase Fluid/Pipes & Fittings/3-Zone Pipe (2P)',params,{'in','out','wall'},{'L1','R1','L2'},{},5}
    };
nuri_lib_fluid_systems_wire(model,blocks);
set_param([model '/y1_ps'],'Unit','Pa');
set_param([model '/y3_ps'],'Unit','J/kg');
set_param([model '/y4_ps'],'Unit','W');
set_param(model,'SaveFormat','Dataset','RelTol','1e-8','AbsTol','1e-10');
header='t_s,p_B_Pa,T_B_K,u_B_J_kg,Q_H_W,z_L,z_M,z_V';
end
function data = read_ports(out,header)
    data=out.tout(:);
    for j=1:5
        series=out.yout{j}.Values.Data;
        if size(series,1)==length(out.tout)
            values=reshape(series,length(out.tout),[]);
        else
            values=reshape(series,[],length(out.tout))';
        end
        data=[data,values]; %#ok<AGROW>
    end
    assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
end

function moving_boundary(output_folder)
% 10 ms 원본과 125 µs 참조를 별도 보관한다. 허용 오차와 101개 출력 시점은 동일하다.
ids = [10 11 14 16 18 20 22];
rates = [0.055 0.007 0.067 0.075 0.085 0.060 0.063];
temperatures = [320 530 370 350 400 290 350];
steps = [1e-2 1e-3 5e-4 2.5e-4 1.25e-4];
original = [];
fine = [];
differences = [];
for i = 1:numel(ids)
    if ids(i) == 11
        [model,header] = build_case(11);
    else
        [model,header] = build_case(10);
    end
    cleanup = onCleanup(@() close_system(model,0));
    set_param([model '/flow'],'constant',num2str(rates(i),17));
    set_param([model '/b6'],'temperature',num2str(temperatures(i),17));
    set_param(model,'SimscapeLogType','all','SimscapeLogName','simlog');
    samples = cell(size(steps));
    for j = 1:numel(steps)
        out = sim(model,'TimeOut',90,'MaxStep',num2str(steps(j),17));
        ports = read_ports(out,header);
        node = out.simlog.b9;
        assert(max(abs(node.p.series.time-ports(:,1))) < 1e-12);
        samples{j} = [repmat(ids(i),101,1), ports, node.p.series.values('Pa'), ...
            node.u_in.series.values('J/kg'), node.u_out.series.values('J/kg')];
        assert(all(isfinite(samples{j}),'all'));
    end
    original = [original; samples{1}]; %#ok<AGROW>
    fine = [fine; samples{end}]; %#ok<AGROW>
    % 구역 경계 근방의 입구 에너지 절대 차이와 열유량·증기 분율의 최대 상대 차이.
    for j = 1:numel(steps)-1
        delta = max(abs(samples{j}-samples{end}),[],1);
        scale = max(abs(samples{end}),[],1);
        differences = [differences; ids(i),steps(j),delta(11),delta(6)/scale(6),delta(9)/scale(9)]; %#ok<AGROW>
    end
    fprintf('3Z moving %d: %d samples at %d step limits\n',ids(i),size(ports,1),numel(steps));
    clear cleanup
end
prefix = fullfile(output_folder,'simscape_lib_fluid_systems_three_zone_moving_');
all_fields = ['case,' header ',p_Pa,u_in_J_kg,u_out_J_kg'];
write_samples([prefix 'original.csv'],all_fields,original);
write_samples([prefix 'fine.csv'],all_fields,fine);
write_samples([prefix 'steps.csv'],'case,max_step_s,u_in_abs_J_kg,Q_H_rel,z_V_rel',differences);
end

function write_samples(file,header,data)
fid = fopen(file,'w');
assert(fid >= 0);
closer = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',header);
fmt = ['%d,' repmat('%.17e,',1,size(data,2)-2) '%.17e\n'];
fprintf(fid,fmt,data');
end
