function model = c21_contact_model()
% ARGESIM C21 연속 접촉 튀는 공을 Simulink 기본 블록으로 만든다.
% Heitmann, Junglas, Petrucha, SNE 31(1), 2021, 그림 4~6의 구조를 따른다:
%   적분기 v, x, w. Switch로 비행/접촉의 우변을 고른다.
%   모드는 트리거 서브시스템(toggle)이 바꾼다. 트리거는 Hit Crossing이 감시 함수의 하강 교차에서 낸다.
%   감시 함수: 비행 hC = x + w, 접촉 hF = -k x - d v. Memory가 대수 루프를 끊는다.
%   v = 0 교차는 별도 Hit Crossing으로 걸음을 맞추어 최대 높이와 최대 눌림을 기록한다.
model = 'c21_contact';
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
HIT_CROSSING = ['simulink/Discontinuities/Hit ' newline 'Crossing'];
g = '9.81'; beta = '0.002'; k = '1e6'; d = '500';

add_block('simulink/Continuous/Integrator', [model '/v_int'], 'InitialCondition', '0');
add_block('simulink/Continuous/Integrator', [model '/x_int'], 'InitialCondition', '10');
add_block('simulink/Continuous/Integrator', [model '/w_int'], 'InitialCondition', '0');

% 비행 가속도 -g - beta v|v|
add_block('simulink/Math Operations/Abs', [model '/abs_v']);
add_block('simulink/Math Operations/Product', [model '/v_absv']);
add_block('simulink/Math Operations/Gain', [model '/drag'], 'Gain', ['-' beta]);
add_block('simulink/Math Operations/Bias', [model '/flight_acc'], 'Bias', ['-' g]);
% 접촉 가속도 -g - k x - d v
add_block('simulink/Math Operations/Gain', [model '/kx'], 'Gain', ['-' k]);
add_block('simulink/Math Operations/Gain', [model '/dv'], 'Gain', ['-' d]);
add_block('simulink/Math Operations/Sum', [model '/force'], 'Inputs', '++');
add_block('simulink/Math Operations/Bias', [model '/contact_acc'], 'Bias', ['-' g]);
% 눌림 w의 도함수: 접촉 -v, 비행 -(k/d) w
add_block('simulink/Math Operations/Gain', [model '/minus_v'], 'Gain', '-1');
add_block('simulink/Math Operations/Gain', [model '/relax'], 'Gain', ['-' k '/' d]);
% 감시 함수
add_block('simulink/Math Operations/Sum', [model '/y'], 'Inputs', '++');

switch_parameters = {'Criteria', 'u2 > Threshold', 'Threshold', '0.5'};
add_block('simulink/Signal Routing/Switch', [model '/acc_switch'], switch_parameters{:});
add_block('simulink/Signal Routing/Switch', [model '/wdot_switch'], switch_parameters{:});
add_block('simulink/Signal Routing/Switch', [model '/event_switch'], switch_parameters{:});
add_block('simulink/Discrete/Memory', [model '/memory']);
add_block(HIT_CROSSING, [model '/hit'], ...
    'HitCrossingOffset', '0', 'HitCrossingDirection', 'falling', 'ShowOutputPort', 'on');

% 모드를 뒤집는 트리거 서브시스템
add_block('simulink/Ports & Subsystems/Triggered Subsystem', [model '/toggle']);
delete_line([model '/toggle'], 'In1/1', 'Out1/1');
delete_block([model '/toggle/In1']);
set_param([model '/toggle/Trigger'], 'TriggerType', 'rising');
add_block('simulink/Discrete/Unit Delay', [model '/toggle/previous'], 'InitialCondition', '0', 'SampleTime', '-1');
add_block('simulink/Math Operations/Bias', [model '/toggle/flip_bias'], 'Bias', '1');
add_block('simulink/Math Operations/Gain', [model '/toggle/flip_gain'], 'Gain', '-1');
add_line([model '/toggle'], 'previous/1', 'flip_gain/1');
add_line([model '/toggle'], 'flip_gain/1', 'flip_bias/1');
add_line([model '/toggle'], 'flip_bias/1', 'Out1/1');
add_line([model '/toggle'], 'flip_bias/1', 'previous/1');
set_param([model '/toggle/Out1'], 'InitialOutput', '0');

% v = 0 교차에 걸음을 맞추는 Hit Crossing (양쪽 방향)
add_block(HIT_CROSSING, [model '/v_zero'], ...
    'HitCrossingOffset', '0', 'HitCrossingDirection', 'either', 'ShowOutputPort', 'on');

add_block('simulink/Sinks/Out1', [model '/x_out'], 'Port', '1');
add_block('simulink/Sinks/Out1', [model '/v_out'], 'Port', '2');
add_block('simulink/Sinks/Out1', [model '/w_out'], 'Port', '3');
add_block('simulink/Sinks/Out1', [model '/v_hit_out'], 'Port', '4');

add_line(model, 'v_int/1', 'x_int/1');
add_line(model, 'v_int/1', 'abs_v/1');
add_line(model, 'v_int/1', 'v_absv/1');
add_line(model, 'abs_v/1', 'v_absv/2');
add_line(model, 'v_absv/1', 'drag/1');
add_line(model, 'drag/1', 'flight_acc/1');
add_line(model, 'x_int/1', 'kx/1');
add_line(model, 'v_int/1', 'dv/1');
add_line(model, 'kx/1', 'force/1');
add_line(model, 'dv/1', 'force/2');
add_line(model, 'force/1', 'contact_acc/1');
add_line(model, 'contact_acc/1', 'acc_switch/1');
add_line(model, 'memory/1', 'acc_switch/2');
add_line(model, 'flight_acc/1', 'acc_switch/3');
add_line(model, 'acc_switch/1', 'v_int/1');
add_line(model, 'v_int/1', 'minus_v/1');
add_line(model, 'w_int/1', 'relax/1');
add_line(model, 'minus_v/1', 'wdot_switch/1');
add_line(model, 'memory/1', 'wdot_switch/2');
add_line(model, 'relax/1', 'wdot_switch/3');
add_line(model, 'wdot_switch/1', 'w_int/1');
add_line(model, 'x_int/1', 'y/1');
add_line(model, 'w_int/1', 'y/2');
add_line(model, 'force/1', 'event_switch/1');
add_line(model, 'memory/1', 'event_switch/2');
add_line(model, 'y/1', 'event_switch/3');
add_line(model, 'event_switch/1', 'hit/1');
add_line(model, 'hit/1', 'toggle/Trigger');
add_line(model, 'toggle/1', 'memory/1');
add_line(model, 'v_int/1', 'v_zero/1');
add_line(model, 'x_int/1', 'x_out/1');
add_line(model, 'v_int/1', 'v_out/1');
add_line(model, 'w_int/1', 'w_out/1');
add_block('simulink/Signal Attributes/Data Type Conversion', [model '/hit_double'], 'OutDataTypeStr', 'double');
add_line(model, 'v_zero/1', 'hit_double/1');
add_line(model, 'hit_double/1', 'v_hit_out/1');

set_param(model, 'StopTime', '30', 'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
    'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout', 'SaveState', 'off', ...
    'LimitDataPoints', 'off', 'MaxStep', 'auto', 'ReturnWorkspaceOutputs', 'on');
end
