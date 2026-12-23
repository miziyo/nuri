function result = simscape_lib_electrical_latch_probe(output_folder, selected, tolerance_factor)
% 작업 178 (정확도 감사 8차): 느린 입력에서 S-R Latch와 D Flip-Flop의 출력이 바뀌는 순간을 잰다 (보호된 블록이라 단자만 본다).
% 사용법과 풀이기는 simscape_lib_electrical_rest1.m, simscape_record_tools.m과 같다.
%
% 공통: 입력 용량 0, 전파 지연 1 us, V_OL 0.1 V, V_OH 5 V, V_IL 2 V, V_IH 3 V, R_out 25 Ohm. 입력은 전압 원천이다.
% latch_probe_R<기울기><부하>: S를 0에서 5 V까지 올리고, R은 0 V다. 기울기 1, 2, 3 = 5 V를 1000, 100, 10 us에 올림.
%   부하 a = 10 kOhm, b = 50 Ohm (출력이 2/3로 준다), c = 10 kOhm과 (1 Ohm + 100 nF)의 병렬. 열: [t, S, R, Q].
% latch_probe_H<k>: 잡힌 뒤 S를 0으로 내리고 R을 0에서 5 V까지 1000 us에 올린다 (풀리는 순간). k = 1 부하 a, 2 부하 b.
% latch_probe_C<S x 10>: 잡힌 뒤 S를 그 전압에 두고 R을 0에서 5 V까지 1000 us에 올린다. latch_probe_K23: R을 2.3 V에 두고 S를 올린다.
% flip_flop_probe_<가장자리><D><기울기>: 클록을 0 → 5 → 0 V (rising, falling 모두 지남)로 움직인다. 처음 Q는 Low다. 열: [t, D, Clk, Q].
%   가장자리 F = falling, R = rising. D 자리의 두 숫자는 D 전압 x 10 (예: 28 = 2.8 V). 기울기 1, 2, 3은 위와 같다.
% 'flip_flop_probe_H...'는 처음 Q가 High인 같은 탐침이다 (H 뒤에 가장자리).

T = simscape_record_tools();
prefix = 'simscape_lib_electrical_';
names = {'latch_probe_R1a', 'latch_probe_R2a', 'latch_probe_R3a', 'latch_probe_R1b', 'latch_probe_R2b', 'latch_probe_R3b', ...
    'latch_probe_R1c', 'latch_probe_R2c', 'latch_probe_R3c', 'latch_probe_H1', 'latch_probe_H2', 'latch_probe_C21', ...
    'latch_probe_C23', 'latch_probe_C27', 'latch_probe_C50', 'latch_probe_K23', ...
    'flip_flop_probe_F501', 'flip_flop_probe_F502', 'flip_flop_probe_F503', 'flip_flop_probe_F241', 'flip_flop_probe_F261', ...
    'flip_flop_probe_F281', 'flip_flop_probe_F301', 'flip_flop_probe_R501', 'flip_flop_probe_R502', 'flip_flop_probe_R503', ...
    'flip_flop_probe_R241', 'flip_flop_probe_R261', 'flip_flop_probe_R281', 'flip_flop_probe_R301', 'flip_flop_probe_HF001', ...
    'flip_flop_probe_HF221', 'flip_flop_probe_HF241', 'flip_flop_probe_HR001', 'flip_flop_probe_HR221', 'flip_flop_probe_HR241'};
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(key) build_case(T, key);
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(T, key)
L = 'ee_lib/Integrated Circuits/Logic/';
name = key(find(key == '_', 1, 'last') + 1:end);
rise_s = [1e-3, 1e-4, 1e-5];
parameters = {'C_in', '0', 'Delay_unit', 's', 'Delay', '1e-6', 'V_OL', '0.1'};
load = 'a';
if startsWith(key, 'latch')
    kind = 'S-R Latch';
    if name(1) == 'R'
        T_rise = rise_s(str2double(name(2)));
        first = {[0, T_rise, 1.2 * T_rise], [0, 5, 5]};
        second = {[0, 1.2 * T_rise], [0, 0]};
        load = name(3);
    elseif name(1) == 'C'
        hold_V = str2double(name(2:3)) / 10;
        first = {[0, 1e-5, 2e-5, 3e-5, 1.2e-3], [0, 5, 5, hold_V, hold_V]};
        second = {[0, 1e-4, 1.1e-3, 1.2e-3], [0, 0, 5, 5]};
    elseif name(1) == 'K'
        first = {[0, 1e-4, 1.1e-3, 1.2e-3], [0, 0, 5, 5]};
        second = {[0, 1.2e-3], str2double(name(2:3)) / 10 * [1, 1]};
    else
        T_rise = 1e-3;
        first = {[0, 1e-5, 2e-5, 3e-5, 1.2e-3], [0, 5, 5, 0, 0]};
        second = {[0, 1e-4, 1.1e-3, 1.2e-3], [0, 0, 5, 5]};
        load = char('a' + str2double(name(2)) - 1);
    end
else
    kind = 'D Flip-Flop';
    if name(1) == 'H'
        name = name(2:end);
        parameters = [parameters, {'outputLogic_specify', 'on', 'outputLogic_priority', 'High', 'outputLogic', '1'}];
    end
    edges = struct('F', 'falling', 'R', 'rising');
    parameters = [parameters, {'edgeTrigger', ['ee.enum.ic.edgeTrigger.' edges.(name(1))]}];
    T_rise = rise_s(str2double(name(4)));
    first = {[0, 2.4 * T_rise], str2double(name(2:3)) / 10 * [1, 1]};
    second = {[0, 0.1, 1.1, 1.3, 2.3, 2.4] * T_rise, [0, 0, 5, 5, 0, 0]};
end
stop_s = second{1}(end);
blocks = {signal_table('Table1', first, 'u1'); T.voltage_source('Source1', 'u1', 'in1'); T.voltage_sensor('Sensor1', 'in1', 'y1')
    signal_table('Table2', second, 'u2'); T.voltage_source('Source2', 'u2', 'in2'); T.voltage_sensor('Sensor2', 'in2', 'y2')
    {'Logic', [L kind], parameters, {'L1', 'in1', 'L2', 'in2', 'R1', 'q'}}; T.voltage_sensor('Sensor3', 'q', 'y3')
    T.resistor('Load', 'q', 'ground', 1e4 * (load ~= 'b') + 50 * (load == 'b'))};
if load == 'c'
    % 출력단의 용량과 바로 병렬이면 풀이기가 멈춘다. 1 Ohm을 직렬로 둔다.
    blocks = [blocks; {T.resistor('Series', 'q', 'qc', 1); T.capacitor('Capacitor', 'qc', 'ground', 100e-9, 0.1)}];
end
if startsWith(key, 'flip')
    blocks = [blocks; {T.resistor('LoadN', 'qn', 'ground', 1e4)}];
    blocks{7}{4} = [blocks{7}{4}, {'R2', 'qn'}];
end
case_data = struct('blocks', {blocks}, 'stop_s', stop_s, 'steps', 1200);
end

function block = signal_table(name, points, node)
block = {name, 'simulink/Sources/From Workspace', {'VariableName', mat2str([points{1}', points{2}'], 17), 'ZeroCross', 'on'}, {'signal', node}};
end
