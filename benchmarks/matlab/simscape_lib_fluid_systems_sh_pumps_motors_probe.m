function varargout = simscape_lib_fluid_systems_sh_pumps_motors_probe(varargin)
% 작업 505i (lib_fluid_systems): Hydraulics (SH) Pumps and Motors 블록 10개의 정적 탐침.
% 사용: simscape_lib_fluid_systems_sh_pumps_motors_probe()
%         -> benchmarks/data/simscape_lib_fluid_systems_sh_pumps_motors_probe_*.csv
%       simscape_lib_fluid_systems_sh_pumps_motors_probe(폴더)          다른 폴더에 쓴다
%       log = simscape_lib_fluid_systems_sh_pumps_motors_probe('run', elements, signals, time, options)
%         -> 회로를 만들어 풀고 Simscape 기록을 돌려준다 (동적 시험 스크립트가 쓴다)
% 블록에는 상태가 없다 (사판과 각 센서만 적분 상태가 있다). 그래서 포트의 압력, 속도, 신호를 강제한다.
% 시각 k부터 k + 0.9까지 k번째 점을 유지하고, 시각 k + 0.9의 값을 쓴다. 압력은 계기 압력, 유량은 부피 유량이다.
% 유체는 Custom Hydraulic Fluid 기본값이다 (밀도 850 kg/m^3, 동점성 계수 18e-6 m^2/s).
%   이름 끝이 _fluid2인 파일은 밀도 700 kg/m^3, 동점성 계수 40e-6 m^2/s다.
% 변형마다의 매개변수는 아래 각 탐침 함수에 있다. 열 이름의 번호가 그 순서다 (1부터).
if nargin > 0 && strcmp(varargin{1}, 'run')
    varargout{1} = run_model(varargin{2:end});
    return
end
folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
if nargin > 0
    folder = varargin{1};
end
warning('off', 'all');
rng(1);
fluids = {{}, {'density', '700', 'viscosity_kin', '40e-6'}};
suffix = {'', '_fluid2'};
for k = 1:2
    probe_machines(folder, fluids{k}, suffix{k});
    probe_centrifugal(folder, fluids{k}, suffix{k});
    probe_centrifugal_2d(folder, fluids{k}, suffix{k});
end
probe_displacement(folder);
probe_jet_pump(folder);
probe_porting_plate(folder);
probe_kinematics(folder);
end

function probe_machines(folder, fluid, suffix)
% 고정·가변 용량 펌프와 모터, 압력 보상 펌프. p1은 P 또는 A, p2는 T 또는 B의 압력이다.
steps = [1e2 1e4 5e4 3e5 1e6 5e6 2e7];
speeds = [1e-3 5e-3 0.1 5 15 60 188 600];
[drop, speed] = ndgrid([-fliplr(steps) 0 steps], [-fliplr(speeds) 0 speeds]);
count = 300;
p1 = [max(drop(:), 0); 10.^(2 + 5.2 * rand(count, 1))];
p2 = [max(-drop(:), 0); 10.^(2 + 5.2 * rand(count, 1))];
w = [speed(:); sign(rand(count, 1) - 0.5) .* 10.^(-3 + 5.8 * rand(count, 1))];
stroke = [0.003 * ones(numel(drop), 1); 0.02 * (rand(count, 1) - 0.5)];
other = {'w_nominal', '150', 'pr_nominal', '6e6', 'visc_nominal', '30', 'dens_nominal', '870', 'efficiency_vol', '0.8'};
friction = {'no_load_torque', '0.3', 'torque_pressure_coeff', '2e-6'};
names = {'Fixed-Displacement Pump', 'Fixed-Displacement Motor', 'Variable-Displacement Pump', 'Variable-Displacement Motor'};
pump = {'P', 'p1', 'T', 'p2', 'S', 'w'};
motor = {'A', 'p1', 'B', 'p2', 'S', 'w'};
control = {'C', 'c'};
wires = {pump, motor, [pump control], [motor control]};
sizes = {{'D', '17'}, {'D', '17'}, {'stroke_max', '0.004', 'D_max', '17'}, {'stroke_max', '0.004', 'D_max', '17'}};
% 변형 순서: 블록마다 (해석, 효율 표, 손실 표, 해석에 다른 매개변수). 마지막 둘은 압력 보상 펌프 (기본값, 다른 매개변수).
elements = cell(0, 5);
for n = 1:4
    variants = {{'loss_spec', '1'}, {'loss_spec', '2'}, {'loss_spec', '3'}, [other friction sizes{n}]};
    for k = 1:4
        elements(end + 1, :) = {sprintf('v%d', size(elements, 1) + 1), 'sh_lib', names{n}, variants{k}, wires{n}}; %#ok<AGROW>
    end
end
compensated = 'Variable-Displacement Pressure-Compensated Pump';
elements(end + 1, :) = {'v17', 'sh_lib', compensated, {}, pump};
elements(end + 1, :) = {'v18', 'sh_lib', compensated, [other {'D_max', '3e-6', 'pr_set', '5e6', 'pr_reg', '2e6', ...
    'efficiency_tot', '0.6'}], pump};
signals = {'p1', 'p', p1; 'p2', 'p', p2; 'w', 'w', w; 'c', 'm', stroke};
log = hold_run(elements, signals, fluid);
record = [p1, p2, w, stroke];
header = {'p1_Pa', 'p2_Pa', 'w_rad_s', 'stroke_m'};
for n = 1:18
    item = log.(sprintf('v%d', n));
    if n <= 16
        flow = item.flow_rate; torque = item.torque;
    else
        flow = item.pump_delivery; torque = item.trq_shaft;
    end
    record = [record, held(flow, 'm^3/s'), held(torque, 'N*m')]; %#ok<AGROW>
    header = [header, sprintf('q%d_m3_s', n), sprintf('torque%d_N_m', n)]; %#ok<AGROW>
end
write_record(folder, ['machines' suffix], header, record);
end

function probe_displacement(folder)
% 가변 용량 펌프의 제어 위치 C와 용량 D (표 방식, 보간, 외삽, 용량 문턱). Δp = 5e5 Pa, ω = 100 rad/s.
stroke = [(-0.02:0.0005:0.02), logspace(-8, -3, 20), -logspace(-8, -3, 20)]';
one = ones(numel(stroke), 1);
table = {'mdl_type', '2'};
uneven = {'displacement_threshold', '2', 'displ_tab', '[-20 -5 3 19 25]', 'D_max', '40'};
variants = {{}, {'displacement_threshold', '2'}, table, [table {'interp_method', '2'}], [table {'extrap_method', '2'}], ...
    [table {'interp_method', '2', 'extrap_method', '2'}], [table uneven], [table {'D_max', '40'}]};
elements = cell(0, 5);
for n = 1:numel(variants)
    elements(n, :) = {sprintf('v%d', n), 'sh_lib', 'Variable-Displacement Pump', variants{n}, ...
        {'P', 'p1', 'T', 'p2', 'S', 'w', 'C', 'c'}};
end
log = hold_run(elements, {'p1', 'p', 5e5 * one; 'p2', 'p', 0 * one; 'w', 'w', 100 * one; 'c', 'm', stroke}, {});
record = stroke;
header = {'stroke_m'};
for n = 1:numel(variants)
    item = log.(sprintf('v%d', n));
    record = [record, (held(item.flow_rate, 'm^3/s') + held(item.q_leakage, 'm^3/s')) / 100]; %#ok<AGROW>
    header{end + 1} = sprintf('displacement%d_m3_rad', n); %#ok<AGROW>
end
write_record(folder, 'displacement', header, record);
end

function probe_centrifugal(folder, fluid, suffix)
% 원심 펌프, 다항식 방식과 1-D 표 방식. q는 P에서 나가는 유량이다. p_T = 1e5 Pa.
flows = [-8 -3 -1 -0.1 0 0.1 0.5 1 1.5 2 2.5 3 4 6] * 1e-3;
speeds = [-200 -10 -1e-3 0 1e-3 0.1 1 10 50 100 150 220 300 370];
[flow, speed] = ndgrid(flows, speeds);
count = 150;
flow = [flow(:); 1e-2 * (rand(count, 1) - 0.4)];
speed = [speed(:); 400 * (rand(count, 1) - 0.15)];
other = {'c_f', '0.6', 'ref_density', '700', 'design_del', '90', 'ref_velocity', '1500', 'c_1', '200', 'c_2', '5e4', ...
    'c_3', '2e7', 'c_4', '4e5', 'leak_resistance', '5e7', 'T_const', '0.4', 'trq_press_coeff', '3e-6'};
table = {'mdl_type', '2'};
threshold = {'omega_threshold', '5'};
variants = {{}, other, threshold, table, [table {'interp_method', '2'}], [table {'extrap_method', '2'}], ...
    [table {'interp_method', '2', 'extrap_method', '2'}], [table threshold]};
centrifugal_run(folder, ['centrifugal' suffix], fluid, variants, flow, speed);
end

function probe_centrifugal_2d(folder, fluid, suffix)
% 원심 펌프, 2-D 표 방식. ω = 0에서는 토크 = 일률/ω를 풀지 못하므로 ω > 0만 쓴다.
count = 250;
flow = 5e-3 * rand(count, 1) + [zeros(150, 1); -2e-3 * ones(count - 150, 1)];
flow = min(flow, 7e-3);
speed = [335 + 31 * rand(150, 1); 10 + 420 * rand(count - 150, 1)];
table = {'mdl_type', '3'};
variants = {table, [table {'interp_method', '2'}], [table {'extrap_method', '2'}], ...
    [table {'interp_method', '2', 'extrap_method', '2'}]};
centrifugal_run(folder, ['centrifugal_2d' suffix], fluid, variants, flow, speed);
end

function centrifugal_run(folder, name, fluid, variants, flow, speed)
elements = cell(0, 5);
signals = {'w', 'w', speed; 'pt', 'p', 1e5 * ones(numel(flow), 1)};
for n = 1:numel(variants)
    elements(n, :) = {sprintf('v%d', n), 'sh_lib', 'Centrifugal Pump', variants{n}, {'P', sprintf('q%d', n), 'T', 'pt', 'S', 'w'}};
    signals(end + 1, :) = {sprintf('q%d', n), 'q', -flow}; %#ok<AGROW>  원천은 신호만큼 절점에 넣는다
end
log = hold_run(elements, signals, fluid);
record = [flow, speed];
header = {'q_m3_s', 'w_rad_s'};
for n = 1:numel(variants)
    item = log.(sprintf('v%d', n)).pump_model;
    record = [record, held(item.pressure_differential, 'Pa'), held(item.shaft_torque, 'N*m')]; %#ok<AGROW>
    header = [header, sprintf('dp%d_Pa', n), sprintf('torque%d_N_m', n)]; %#ok<AGROW>
end
write_record(folder, name, header, record);
end

function probe_jet_pump(folder)
% 제트 펌프. 유량이 모두 0이면 블록이 0으로 나누어 멈춘다. 그래서 점마다 따로 푼다.
points = [1e6 1e5 3e5; 1e6 3e5 1e5; 1e6 5e5 5e5; 1e5 1e6 3e5; 1e5 3e5 1e6; 3e5 1e5 1e6; 3e5 1e6 1e5; 1e6 0 0; ...
    1e6 1e5 9e5; 1e6 1e5 6e5; 1e4 1e3 2e3; 10 1 2; 1e6 9e5 1e5; 1e5 1e5 0; 5e6 0 1e6];
other = {'A_n', '2e-4', 'A_th', '5e-4', 'a', '0.4', 'K_n', '0.1', 'K_en', '0.03', 'K_th', '0.2', 'K_di', '0.15'};
variants = {{}, other};
record = zeros(0, 8);
for n = 1:2
    for k = 1:size(points, 1)
        p = points(k, :);
        log = hold_run({'v1', 'sh_lib', 'Jet Pump', variants{n}, {'A', 'pa', 'S', 'ps', 'P', 'pp'}}, ...
            {'pa', 'p', p(1); 'ps', 'p', p(2); 'pp', 'p', p(3)}, {});
        item = log.v1;
        record(end + 1, :) = [n, p, held(item.q_1, 'm^3/s'), held(item.q_2, 'm^3/s'), held(item.N.p, 'Pa'), ...
            held(item.efficiency, '1')]; %#ok<AGROW>
    end
end
write_record(folder, 'jet_pump', {'variant', 'p_A_Pa', 'p_S_Pa', 'p_P_Pa', 'q_1_m3_s', 'q_2_m3_s', 'p_N_Pa', 'efficiency'}, record);
end

function probe_porting_plate(folder)
% 포트판 가변 오리피스. 앞부분은 Δp = 1e6 Pa에서 각도 G, 뒷부분은 각도 7개에서 Δp를 바꾼다.
angle = [linspace(-0.3, 0.4, 150), linspace(2.7, 3.3, 100), -16:0.25:22]';
drop = 1e6 * ones(numel(angle), 1);
steps = logspace(0, 7, 15);
[a, b] = ndgrid([0.02 0.06 0.1 0.15 1 3.05 3.2], [-fliplr(steps) 0 steps]);
angle = [angle; a(:)];
drop = [drop; b(:)];
other = {'piston_pitch_radius', '0.04', 'orifice_diam', '0.006', 'pressure_angle', '0.13', 'phase_angle', '0.3', ...
    'tr_slot_angle', '0.04', 'tr_slot_area', '5e-6', 'C_d', '0.7', 'Re_cr', '50', 'A_leak', '1e-7'};
variants = {{}, other, {'tr_slot_angle', '0.001'}, {'pressure_angle', '0.09', 'tr_slot_angle', '0.03'}, ...
    {'pressure_angle', '0.14', 'tr_slot_angle', '0.08'}, {'phase_angle', '-1'}};
elements = cell(0, 5);
for n = 1:numel(variants)
    elements(n, :) = {sprintf('v%d', n), 'sh_lib', 'Porting Plate Variable Orifice', variants{n}, {'A', 'p1', 'B', 'p2', 'G', 'g'}};
end
log = hold_run(elements, {'p1', 'p', max(drop, 0); 'p2', 'p', max(-drop, 0); 'g', 'rad', angle}, {});
record = [angle, drop];
header = {'angle_rad', 'dp_Pa'};
for n = 1:numel(variants)
    record = [record, held(log.(sprintf('v%d', n)).q, 'm^3/s')]; %#ok<AGROW>
    header{end + 1} = sprintf('q%d_m3_s', n); %#ok<AGROW>
end
write_record(folder, 'porting_plate', header, record);
end

function probe_kinematics(folder)
% 사판과 각 센서. 구동기 속도, 축 속도, 피스톤에 주는 힘을 0.01 s 간격의 꺾은선으로 준다.
time = (0:0.01:3)';
speed = 8 * cos(2 * time) + 3;
other = {'act_arm', '0.08', 'pitch_rad', '0.03', 'h_off', '0.02', 'phase_angle', '0.7', 'act_init_disp', '0.02', 'mu_visc', '20'};
variants = {{}, other};
elements = cell(0, 5);
signals = {'w', 'w', speed; 'v', 'v', 0.03 * sin(3 * time) + 0.01; 'back', 'w', -9 * ones(numel(time), 1)};
for n = 1:2
    elements(n, :) = {sprintf('v%d', n), 'sh_lib', 'Swash Plate', variants{n}, {'A', 'v', 'P', sprintf('f%d', n), 'S', 'w'}};
    signals(end + 1, :) = {sprintf('f%d', n), 'F', 200 * cos(5 * time) + 50}; %#ok<AGROW>
end
elements(3, :) = {'n1', 'sh_lib', 'Angle Sensor', {'phase_angle', '1.2'}, {'W', 'w'}};
elements(4, :) = {'n2', 'sh_lib', 'Angle Sensor', {'phase_angle', '-1.2'}, {'W', 'back'}};
log = run_model(elements, signals, time, {'MaxStep', '1e-3', 'RelTol', '1e-11', 'AbsTol', '1e-13'});
record = time;
header = {'t_s'};
for n = 1:2
    item = log.(sprintf('v%d', n));
    record = [record, item.rotor_angle.series.values('rad'), item.act_displ.series.values('m'), item.S.w.series.values('rad/s'), ...
        item.A.v.series.values('m/s'), item.P.v.series.values('m/s'), item.act_frc.series.values('N'), ...
        item.pist_frc.series.values('N'), item.rotor_trq.series.values('N*m')]; %#ok<AGROW>
    for name = {'rotor_angle%d_rad', 'x%d_m', 'w%d_rad_s', 'v_A%d_m_s', 'v_P%d_m_s', 'f_A%d_N', 'f_P%d_N', 'torque%d_N_m'}
        header{end + 1} = sprintf(name{1}, n); %#ok<AGROW>
    end
end
for n = 1:2
    item = log.(sprintf('n%d', n));
    record = [record, item.rotor_angle.series.values('rad'), item.A.series.values('rad')]; %#ok<AGROW>
    header = [header, sprintf('sensor_rotor_angle%d_rad', n), sprintf('sensor_output%d_rad', n)]; %#ok<AGROW>
end
write_record(folder, 'swash_plate_angle_sensor', header, record);
end

function values = held(node, unit)
% 유지 구간 끝 (짝수 번째 출력)의 값.
values = node.series.values(unit);
values = values(2:2:end);
end

function log = hold_run(elements, signals, fluid)
count = numel(signals{1, 3});
time = reshape([(0:count - 1); (0:count - 1) + 0.9], [], 1);
for k = 1:size(signals, 1)
    signals{k, 3} = repelem(signals{k, 3}(:), 2);
end
log = run_model(elements, signals, time, {}, fluid);
end

function write_record(folder, name, header, record)
file_id = fopen(fullfile(folder, ['simscape_lib_fluid_systems_sh_pumps_motors_probe_' name '.csv']), 'w');
fprintf(file_id, '%s\n', strjoin(header, ','));
fprintf(file_id, [strjoin(repmat({'%.15g'}, 1, size(record, 2)), ',') '\n'], record');
fclose(file_id);
fprintf('%s: %d줄, %d열\n', name, size(record, 1), size(record, 2));
end

function log = run_model(elements, signals, time, options, fluid)
% elements: {이름, 라이브러리, 블록, 매개변수, {포트, 절점, ...}}의 행. 절점 hg, rg, tg는 유압·회전·직선 기준이다.
% signals: {절점, 종류, 값 (열 벡터)}의 행. 종류 p, q, w, v, F는 그 물리량의 원천을 절점과 기준 사이에 단다.
%   그 밖의 종류는 신호 단위 이름이고 (m, rad, 1), 절점은 물리 신호다. 값은 time의 꺾은선이다.
if nargin < 5
    fluid = {};
end
model = 'lib_fluid_systems_sh_pm';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('nesl_utility');
cleanup = onCleanup(@() close_system(model, 0));
at = @(name) [model '/' name];
sources = struct('p', {{'Hydraulic Pressure Source', 'Pa', 'P', 'T', 'hg'}}, 'q', {{'Hydraulic Flow Rate Source', 'm^3/s', 'P', 'T', 'hg'}}, ...
    'w', {{'Ideal Angular Velocity Source', 'rad/s', 'R', 'C', 'rg'}}, 'v', {{'Ideal Translational Velocity Source', 'm/s', 'R', 'C', 'tg'}}, ...
    'F', {{'Ideal Force Source', 'N', 'R', 'C', 'tg'}});
references = {'hg', 'Hydraulic Reference', 'P'; 'rg', 'Mechanical Rotational Reference', 'W'; 'tg', 'Mechanical Translational Reference', 'V'};
kinds = signals(:, 2);
used = [any(ismember(kinds, {'p', 'q'})), any(strcmp(kinds, 'w')), any(ismember(kinds, {'v', 'F'}))];
nodes = containers.Map();
for k = find(used)
    add_block(library_block('fl_lib', references{k, 2}), at(references{k, 1}));
    nodes(references{k, 1}) = {references{k, 1}, references{k, 3}};
end
add_block('nesl_utility/Solver Configuration', at('solver'));
solver = get_param(at('solver'), 'PortHandles');
base = references{find(used, 1), 1};
ground = get_param(at(base), 'PortHandles');
ground = [ground.LConn, ground.RConn];
add_line(model, solver.RConn(1), ground(1));
if used(1)
    if mod(numel(fluid), 2) == 1
        add_block(library_block('sh_lib', fluid{1}), at('fluid'));      % 예: {'Hydraulic Fluid', 'SelFluid', '2'}
        fluid = fluid(2:end);
    else
        add_block(library_block('fl_lib', 'Custom Hydraulic Fluid'), at('fluid'));
    end
    for k = 1:2:numel(fluid)
        set_param(at('fluid'), fluid{k}, fluid{k + 1});
    end
    handles = get_param(at('fluid'), 'PortHandles');
    add_line(model, handles.RConn(1), ground(1));
end
workspace = get_param(model, 'ModelWorkspace');
for k = 1:size(signals, 1)
    [node, kind, values] = signals{k, :};
    assignin(workspace, ['s_' node], [time(:), values(:)]);
    add_block('simulink/Sources/From Workspace', at(['s_' node]), 'VariableName', ['s_' node], 'SampleTime', '0', ...
        'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
    unit = kind;
    if isfield(sources, kind)
        unit = sources.(kind){2};
    end
    add_block('nesl_utility/Simulink-PS Converter', at(['c_' node]), 'Unit', unit);
    signal = get_param(at(['s_' node]), 'PortHandles');
    converter = get_param(at(['c_' node]), 'PortHandles');
    add_line(model, signal.Outport(1), converter.Inport(1));
    if ~isfield(sources, kind)
        nodes(node) = {['c_' node], 'output'};
        continue
    end
    item = sources.(kind);
    add_block(library_block('fl_lib', item{1}), at(['d_' node]));
    drive = get_param(at(['d_' node]), 'PortHandles');
    add_line(model, converter.RConn(1), drive.RConn(1));     % 원천 포트: RConn(1)이 신호 입력이다
    reference = nodes(item{5});
    simscape.addConnection(at(['d_' node]), item{4}, at(reference{1}), reference{2});
    nodes(node) = {['d_' node], item{3}};
end
for n = 1:size(elements, 1)
    [name, library, block, parameters, wires] = elements{n, :};
    add_block(library_block(library, block), at(name));
    for k = 1:2:numel(parameters)
        set_param(at(name), parameters{k}, parameters{k + 1});
    end
    for k = 1:2:numel(wires)
        if isKey(nodes, wires{k + 1})
            other = nodes(wires{k + 1});
            simscape.addConnection(at(name), wires{k}, at(other{1}), other{2});
        else
            nodes(wires{k + 1}) = {name, wires{k}};
        end
    end
end
set_param(model, 'StopTime', num2str(time(end), 17), 'Solver', 'ode15s', 'RelTol', '1e-9', 'AbsTol', '1e-12', 'MaxStep', '1', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(time(:)', 17), 'ReturnWorkspaceOutputs', 'on', ...
    'SimscapeLogType', 'all', 'SimscapeLogName', 'simlog', 'SimscapeLogLimitData', 'off');
for k = 1:2:numel(options)
    set_param(model, options{k}, options{k + 1});
end
out = sim(model, 'TimeOut', 500);
log = out.simlog;
end

function path = library_block(library, name)
% 블록 이름의 줄바꿈을 무시하고 라이브러리에서 경로를 찾는다.
load_system(library);
paths = find_system(library, 'LookUnderMasks', 'all', 'FollowLinks', 'off');
plain = strrep(paths, newline, ' ');
match = find(endsWith(plain, ['/' name]));
if isempty(match)
    error('%s에서 %s를 찾지 못했다.', library, name);
end
path = paths{match(1)};
end