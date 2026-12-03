function model = simscape_synchronizer(output_folder, build_name)
% 작업 046: Simscape Driveline Synchronizer와 Double-Sided Synchronizer (기본 매개변수)의 시험 모델 SY1~SY6, DS1~DS3을 풀어 CSV로 쓴다.
% 사용: simscape_synchronizer()              -> benchmarks/data/simscape_synchronizer_<이름>.csv
%       simscape_synchronizer(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_synchronizer([], 'SY1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/046-synchronizer/sy_nuri.jl, ds_nuri.jl과 같은 블록, 같은 매개변수). 모두 3 s.
%   Synchronizer 포트: LConn(1) = S, LConn(2) = R, RConn(1) = X1, RConn(2) = X2, RConn(3) = H.
%   관성 JH 0.05 (20 rad/s) — H, 관성 JR 0.1 (0) — R, 감쇠 0.05 (H − 기준), 0.3 (R − 기준). S: 질량 1 kg (처음 속도 0), 힘 원천 F.
%   SY1 (model clutch): F = 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (2.0 s).
%   SY2: SY1과 같고 model backlash.  SY3: SY1과 같고 model dynamicmodal.
%   SY4 (넘침, clutch): F = 계단 0 s +300, 0.5 s +400, 2.0 s −1500 N.
%   SY5 (clutch, 처음 locked, dog X0 15 mm, cone X0 3.2 mm, ω_H0 = ω_R0 = 10): F = 계단 0.5 s −780 N.
%   SY6 (clutch, 처음 coneLocked, dog X0 4.2 mm, cone X0 3.5 mm, ω_H0 = ω_R0 = 10): F = 450 N + 램프 800 N/s (0.5 s) + 램프 −800 N/s (0.8 s).
%   출력: [ω_H, ω_R, X1, X2].
%   Double-Sided 포트: LConn = (S, R, HA), RConn = (X1, X2, HB).
%   관성 JA 0.05 (HA, 20 rad/s), JB 0.05 (HB, −10 rad/s), JR 0.1 (R, 0), 감쇠 0.05 (HA), 0.05 (HB), 0.3 (R), 모두 기준으로. S: 질량 1 kg.
%   F = 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (1.5 s) + 계단 +780 N (2.5 s).
%   DS1 model clutch, DS2 backlash, DS3 dynamicmodal. 출력: [ω_HA, ω_R, ω_HB, X1, X2].
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 301개 (0.01 s 간격).

model = '';
names = {'SY1', 'SY2', 'SY3', 'SY4', 'SY5', 'SY6', 'DS1', 'DS2', 'DS3'};
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    name = names{k};
    model = build_case(name);
    set_param(model, 'StopTime', '3', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 3, 301)');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_synchronizer_' name '.csv']), 'w');
    if startsWith(name, 'DS')
        fprintf(file_id, 't_s,w_ha,w_r,w_hb,x1,x2\n');
    else
        fprintf(file_id, 't_s,w_h,w_r,x1,x2\n');
    end
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_case(name)
if startsWith(name, 'DS')
    model = build_double_sided(name);
else
    model = build_single(name);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function model = build_single(name)
params = {};
switch name
    case 'SY2'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.backlash'};
    case 'SY3'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal'};
    case 'SY5'
        params = {'initial_state_locked', 'sdl.enum.synchronizerIC.locked', 'dog_clutch_init_pos', '15', ...
            'cone_clutch_init_pos', '3.2'};
    case 'SY6'
        params = {'initial_state_locked', 'sdl.enum.synchronizerIC.coneLocked', 'dog_clutch_init_pos', '4.2', ...
            'cone_clutch_init_pos', '3.5'};
end
w_h = '20';
w_r = '0';
if strcmp(name, 'SY5') || strcmp(name, 'SY6')
    w_h = '10';
    w_r = '10';
end
model = ['synchronizer_' name];
[ref, tref] = new_model(model);
add_block('sdl_lib/Clutches/Synchronizer', [model '/Y'], params{:});
h = add_inertia(model, 'JH', '0.05', w_h);
r = add_inertia(model, 'JR', '0.1', w_r);
link(model, h, ports(model, 'Y').RConn(3));
link(model, r, ports(model, 'Y').LConn(2));
add_two_port(model, 'fl_lib/Mechanical/Rotational Elements/Rotational Damper', 'dH', {'D', '0.05'}, h, ref);
add_two_port(model, 'fl_lib/Mechanical/Rotational Elements/Rotational Damper', 'dR', {'D', '0.3'}, r, ref);
s = ports(model, 'Y').LConn(1);
switch name
    case 'SY4'
        sources = {{'step', 0, 300}, {'step', 0.5, 400}, {'step', 2.0, -1500}};
    case 'SY5'
        sources = {{'step', 0.5, -780}};
    case 'SY6'
        sources = {{'step', 0, 450}, {'ramp', 0.5, 800}, {'ramp', 0.8, -800}};
    otherwise
        sources = {{'ramp', 0, 800}, {'ramp', 0.9, -800}, {'step', 2.0, -1500}};
end
add_ring(model, s, tref, sources);
add_speed_output(model, 'SH', h, ref, 1);
add_speed_output(model, 'SR', r, ref, 2);
add_output(model, ports(model, 'Y').RConn(1), 3);
add_output(model, ports(model, 'Y').RConn(2), 4);
end

function model = build_double_sided(name)
params = {};
switch name
    case 'DS2'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.backlash'};
    case 'DS3'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal'};
end
model = ['synchronizer_' name];
[ref, tref] = new_model(model);
add_block('sdl_lib/Clutches/Double-Sided Synchronizer', [model '/Y'], params{:});
ha = add_inertia(model, 'JA', '0.05', '20');
hb = add_inertia(model, 'JB', '0.05', '-10');
r = add_inertia(model, 'JR', '0.1', '0');
link(model, ha, ports(model, 'Y').LConn(3));
link(model, r, ports(model, 'Y').LConn(2));
link(model, hb, ports(model, 'Y').RConn(3));
add_two_port(model, 'fl_lib/Mechanical/Rotational Elements/Rotational Damper', 'dA', {'D', '0.05'}, ha, ref);
add_two_port(model, 'fl_lib/Mechanical/Rotational Elements/Rotational Damper', 'dB', {'D', '0.05'}, hb, ref);
add_two_port(model, 'fl_lib/Mechanical/Rotational Elements/Rotational Damper', 'dR', {'D', '0.3'}, r, ref);
s = ports(model, 'Y').LConn(1);
sources = {{'ramp', 0, 800}, {'ramp', 0.9, -800}, {'step', 1.5, -1500}, {'step', 2.5, 780}};
add_ring(model, s, tref, sources);
add_speed_output(model, 'SA', ha, ref, 1);
add_speed_output(model, 'SR', r, ref, 2);
add_speed_output(model, 'SB', hb, ref, 3);
add_output(model, ports(model, 'Y').RConn(1), 4);
add_output(model, ports(model, 'Y').RConn(2), 5);
end

function [ref, tref] = new_model(model)
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('sdl_lib');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', [model '/Ref']);
add_block('fl_lib/Mechanical/Translational Elements/Mechanical Translational Reference', [model '/TRef']);
ref = ports(model, 'Ref').LConn(1);
tref = ports(model, 'TRef').LConn(1);
link(model, ports(model, 'Solver').RConn(1), ref);
end

function port = add_inertia(model, name, inertia, speed)
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/' name], 'inertia', inertia, ...
    'w_specify', 'on', 'w_priority', 'High', 'w', speed);
port = ports(model, name).LConn(1);
end

function add_ring(model, s, tref, sources)
% 링 질량 1 kg (처음 속도 0)과 힘 원천. sources: {'step' 또는 'ramp', 시작 시각 [s], 크기 [N] 또는 기울기 [N/s]}.
add_block('fl_lib/Mechanical/Translational Elements/Mass', [model '/M'], 'mass', '1', ...
    'v_specify', 'on', 'v_priority', 'High', 'v', '0');
link(model, ports(model, 'M').LConn(1), s);
add_block('simulink/Math Operations/Add', [model '/FSum'], 'Inputs', repmat('+', 1, numel(sources)));
for m = 1:numel(sources)
    source = sources{m};
    block = [model '/F' num2str(m)];
    if strcmp(source{1}, 'step')
        add_block('simulink/Sources/Step', block, 'Time', num2str(source{2}, 17), 'Before', '0', ...
            'After', num2str(source{3}, 17));
    else
        add_block('simulink/Sources/Ramp', block, 'slope', num2str(source{3}, 17), ...
            'start', num2str(source{2}, 17), 'InitialOutput', '0');
    end
    add_line(model, ['F' num2str(m) '/1'], ['FSum/' num2str(m)]);
end
add_block('nesl_utility/Simulink-PS Converter', [model '/SPS'], 'FilteringAndDerivatives', 'zero', 'Unit', 'N');
add_line(model, 'FSum/1', 'SPS/1');
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Force Source', [model '/FS']);
link(model, ports(model, 'SPS').RConn(1), ports(model, 'FS').RConn(1));
link(model, ports(model, 'FS').LConn(1), s);
link(model, ports(model, 'FS').RConn(2), tref);
end

function add_speed_output(model, name, port, ref, k)
sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
add_block(sensor, [model '/' name]);
link(model, ports(model, name).LConn(1), port);
link(model, ports(model, name).RConn(1), ref);
add_output(model, ports(model, name).RConn(2), k);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_two_port(model, path, name, parameters, r_port, c_port)
add_block(path, [model '/' name], parameters{:});
link(model, ports(model, name).LConn(1), r_port);
link(model, ports(model, name).RConn(1), c_port);
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
