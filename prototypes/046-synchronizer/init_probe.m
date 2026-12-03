function init_probe(output_folder, names)
% 046 처음 상태 검은 상자 시험. 기록 3001개 (0~3 s), ode15s RelTol 1e-10, AbsTol 1e-12. CSV: <output_folder>/init_<이름>.csv.
% Synchronizer (sy_probe_build.m과 같은 시험 모델, 출력 [ω_H, ω_R, X1, X2]):
%   SI1: model backlash, initial locked (dog X0 15 mm, cone X0 3.2 mm), ω_H0 = ω_R0 = 10. F = 계단 0.5 s −780 N.
%   SI2: SI1과 같고 model dynamicmodal.
% Double-Sided (ds_probe.m과 같은 시험 모델, 출력 [ω_HA, ω_R, ω_HB, X1, X2]). X는 공통 슬리브 좌표 (A는 direction −1):
%   DI1: lockedA (dog X0 −15 mm, cone X0 −3.2 mm), ω_HA0 = ω_R0 = 10, ω_HB0 = −10. F = 계단 0.5 s +780 N.
%   DI2: coneLockedA (dog −4.2, cone −3.5), ω_HA0 = ω_R0 = 10, ω_HB0 = −10. F = −450 + 램프 −800 N/s (0.5 s) + 램프 +800 N/s (0.8 s).
%   DI3: coneLockedB (dog 4.2, cone 3.5), ω_HB0 = ω_R0 = 10, ω_HA0 = 20. F = 450 + 램프 800 (0.5 s) + 램프 −800 (0.8 s).
%   DI4: lockedB (dog 15, cone 3.2), ω_HB0 = ω_R0 = 10, ω_HA0 = 20. F = 계단 0.5 s −780 N.
if nargin < 2
    names = {'SI1', 'SI2', 'DI1', 'DI2', 'DI3', 'DI4'};
end
for k = 1:numel(names)
    name = names{k};
    try
        model = build(name);
        out = sim(model);
        writematrix([out.tout(:), out.yout], fullfile(output_folder, ['init_' name '.csv']));
        y = out.yout;
        fprintf('%s: 처음 %s | 0.4 s %s | 끝 %s\n', name, mat2str(y(1, :), 7), mat2str(y(401, :), 7), mat2str(y(end, :), 9));
        close_system(model, 0);
    catch ex
        message = ex.message;
        for c = 1:numel(ex.cause)
            message = [message ' | ' ex.cause{c}.message];
        end
        fprintf('%s 실패: %s\n', name, regexprep(message, '\s+', ' '));
        if exist('model', 'var') && bdIsLoaded(model)
            close_system(model, 0);
        end
    end
end
end

function model = build(name)
model = 'init_probe_model';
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
switch name
    case 'SI1'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.backlash', 'initial_state_locked', ...
            'sdl.enum.synchronizerIC.locked', 'dog_clutch_init_pos', '15', 'cone_clutch_init_pos', '3.2'};
        sources = {{'step', 0.5, -780}};
    case 'SI2'
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal', 'initial_state_locked', ...
            'sdl.enum.synchronizerIC.locked', 'dog_clutch_init_pos', '15', 'cone_clutch_init_pos', '3.2'};
        sources = {{'step', 0.5, -780}};
    case 'SI3'
        % SI2와 같고 dog X0 14 mm (앞 멈춤 경계 15 mm에서 뗌).
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal', 'initial_state_locked', ...
            'sdl.enum.synchronizerIC.locked', 'dog_clutch_init_pos', '14', 'cone_clutch_init_pos', '3.2'};
        sources = {{'step', 0.5, -780}};
    case 'SI4'
        % SI3과 같고 initial_state coneLocked (dog 잠김 표시 없음).
        params = {'model', 'sdl.enum.synchronizer_dog_clutch_model.dynamicmodal', 'initial_state_locked', ...
            'sdl.enum.synchronizerIC.coneLocked', 'dog_clutch_init_pos', '14', 'cone_clutch_init_pos', '3.2'};
        sources = {{'step', 0.5, -780}};
    case 'DI1'
        params = {'initial_state_locked', 'sdl.enum.doubleSynchronizerIC.lockedA', 'dog_clutch_init_pos', '-15', ...
            'cone_clutch_init_pos', '-3.2'};
        sources = {{'step', 0.5, 780}};
        speeds = {'10', '10', '-10'};
    case 'DI2'
        params = {'initial_state_locked', 'sdl.enum.doubleSynchronizerIC.coneLockedA', 'dog_clutch_init_pos', '-4.2', ...
            'cone_clutch_init_pos', '-3.5'};
        sources = {{'step', 0, -450}, {'ramp', 0.5, -800}, {'ramp', 0.8, 800}};
        speeds = {'10', '10', '-10'};
    case 'DI3'
        params = {'initial_state_locked', 'sdl.enum.doubleSynchronizerIC.coneLockedB', 'dog_clutch_init_pos', '4.2', ...
            'cone_clutch_init_pos', '3.5'};
        sources = {{'step', 0, 450}, {'ramp', 0.5, 800}, {'ramp', 0.8, -800}};
        speeds = {'20', '10', '10'};
    case {'DZ1', 'DZ2', 'DZ4', 'DZ5'}
        % 처음 위치 0 (Double-Sided는 0이 아닌 처음 위치를 거부한다: A와 B가 같은 X를 반대 방향으로 쓴다).
        states = {'lockedA', 'coneLockedA', '', 'coneLockedB', 'lockedB'};
        params = {'initial_state_locked', ['sdl.enum.doubleSynchronizerIC.' states{str2double(name(3))}]};
        sources = {{'step', 0.5, 300}};
        speeds = {'10', '10', '10'};
    case {'DY1', 'DY2', 'DY4', 'DY5'}
        % dog 처음 위치 0 (두 dog 링 모두 dir X0 >= 0), cone 처음 위치는 잠긴 쪽으로 3.5 mm.
        states = {'lockedA', 'coneLockedA', '', 'coneLockedB', 'lockedB'};
        side = str2double(name(3));
        cone_x = '3.5';
        if side <= 2
            cone_x = '-3.5';
        end
        params = {'initial_state_locked', ['sdl.enum.doubleSynchronizerIC.' states{side}], 'cone_clutch_init_pos', cone_x};
        sources = {{'step', 0.5, 300}};
        speeds = {'10', '10', '10'};
    case 'DI4'
        params = {'initial_state_locked', 'sdl.enum.doubleSynchronizerIC.lockedB', 'dog_clutch_init_pos', '15', ...
            'cone_clutch_init_pos', '3.2'};
        sources = {{'step', 0.5, -780}};
        speeds = {'20', '10', '10'};
end
if startsWith(name, 'SI')
    add_block('sdl_lib/Clutches/Synchronizer', [model '/Y'], params{:});
    h = add_inertia(model, 'JH', '0.05', '10');
    r = add_inertia(model, 'JR', '0.1', '10');
    link(model, h, ports(model, 'Y').RConn(3));
    link(model, r, ports(model, 'Y').LConn(2));
    add_damper(model, 'dH', '0.05', h, ref);
    add_damper(model, 'dR', '0.3', r, ref);
    sensed = {h, r};
    position_ports = [1, 2];
else
    add_block('sdl_lib/Clutches/Double-Sided Synchronizer', [model '/Y'], params{:});
    ha = add_inertia(model, 'JA', '0.05', speeds{1});
    r = add_inertia(model, 'JR', '0.1', speeds{2});
    hb = add_inertia(model, 'JB', '0.05', speeds{3});
    link(model, ha, ports(model, 'Y').LConn(3));
    link(model, r, ports(model, 'Y').LConn(2));
    link(model, hb, ports(model, 'Y').RConn(3));
    add_damper(model, 'dA', '0.05', ha, ref);
    add_damper(model, 'dB', '0.05', hb, ref);
    add_damper(model, 'dR', '0.3', r, ref);
    sensed = {ha, r, hb};
    position_ports = [1, 2];
end
s = ports(model, 'Y').LConn(1);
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
sensor = sprintf('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational\nMotion Sensor');
for m = 1:numel(sensed)
    block = ['SW' num2str(m)];
    add_block(sensor, [model '/' block]);
    link(model, ports(model, block).LConn(1), sensed{m});
    link(model, ports(model, block).RConn(1), ref);
    add_output(model, ports(model, block).RConn(2), m);
end
for m = 1:2
    add_output(model, ports(model, 'Y').RConn(position_ports(m)), numel(sensed) + m);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
    'StopTime', '3', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
    'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 3, 3001)');
end

function port = add_inertia(model, name, inertia, speed)
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', [model '/' name], 'inertia', inertia, ...
    'w_specify', 'on', 'w_priority', 'High', 'w', speed);
port = ports(model, name).LConn(1);
end

function add_damper(model, name, value, a, b)
add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', [model '/' name], 'D', value);
link(model, ports(model, name).LConn(1), a);
link(model, ports(model, name).RConn(1), b);
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function add_output(model, port, k)
converter = ['out' num2str(k) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
link(model, port, ports(model, converter).LConn(1));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
