function model = simscape_discrete(output_folder, build_name)
% 작업 027b: Simscape Foundation 물리 신호의 이산·난수·반복 원천과 가장자리 사건 시험 모델 E1, E2를 풀어 CSV로 쓴다.
% 사용: simscape_discrete()              -> benchmarks/data/simscape_discrete_<이름>.csv
%       simscape_discrete(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_discrete([], 'E1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/027b-discrete/discrete_prototype.jl의 build_e1, build_e2와 같은 블록, 같은 매개변수):
%   E1 (2 s): Random Number (평균 0.5, 분산 2, 씨앗 0, 표본 [0.1 0.03] s), Uniform Random Number (-1~3, 씨앗 7,
%      표본 [0.0731 0.0123] s), Counter (표본 [0.1 0.05] s, 처음 3, 재설정 1, 최대 6), Repeating Sequence
%      불연속과 연속 (처음 -1, offset 0.13 s, 길이 [0.2 0.3 0.1] s, 시작값 [0 2 5], 끝값 [1 4 -1]).
%      원천마다 Transfer Function lag (T 0.2 s, y0 0)를 둔다. 출력 10개: 원천, 지연 출력의 쌍 5개.
%   E2 (2 s): u = sin(2 pi t). sh1 = Sample & Hold (U = u, T = sin(2 pi 3 t + 0.5), Y0 -2),
%      sh2 = Sample & Hold (U = u, T = Step (0.4123 s, 0 -> 1), Y0 0.25).
%      int_rise: Integrator (I = cos(2 pi t) [1/s], 재설정 Rising, R = sin(2 pi 1.5 t + 0.3), 외부 처음값 X0 = Ramp (0.2, 처음 0.5)).
%      int_fall: Integrator (I = 1 [1/s], x0 0.2, 재설정 Falling, R = Step (0.7111 s, 1 -> 0)).
%      int_sat: Integrator (I = 2 cos(2 pi t) [1/s], x0 0, 포화 Both [-0.2, 0.25], 재설정 Rising, R = Step (0.4123 s, 0 -> 1)).
%      tf_lag: Transfer Function lag (T 0.3 s, U = u, 재설정 Either, R = sin(2 pi 1.2 t + 0.2), 외부 처음값 Y0 = 같은 Ramp).
%      tf_ll: leadlag (T1 0.5, T2 0.2, U = 1 + 0.5 sin(2 pi t), 외부 처음값 Y0 = 0.4). tf_ll_int: 같은 U, 내부 y0 0.3.
%      출력 8개: sh1, sh2, int_rise, int_fall, int_sat, tf_lag, tf_ll, tf_ll_int.
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 101개.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'E1', 2; 'E2', 2};
labels = {'t_s,rnd,lag_rnd,uni,lag_uni,cnt,lag_cnt,rsd,lag_rsd,rsc,lag_rsc', ...
    't_s,sh1,sh2,int_rise,int_fall,int_sat,tf_lag,tf_ll,tf_ll_int'};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_discrete_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', labels{k});
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function add_ps(model, library_path, name, varargin)
add_block(['fl_lib/Physical Signals/' library_path], [model '/' name], varargin{:});
end

function link(model, from_port, to_port)
add_line(model, from_port, to_port, 'autorouting', 'on');
end

% 입력이 없는 원천마다 Solver Configuration을 하나 둔다 (서로 이어지지 않은 물리 신호 묶음).
function add_source(model, library_path, name, varargin)
add_ps(model, library_path, name, varargin{:});
solver = ['solver_' name];
add_block('nesl_utility/Solver Configuration', [model '/' solver]);
link(model, ports(model, solver).RConn(1), ports(model, name).RConn(1));
end

% Simulink Sine Wave (A sin(2 pi f t + phase) + bias)를 Simulink-PS 변환기로 물리 신호로 바꾼다.
% 변환기의 RConn이 그 이름의 출력처럼 쓰이도록 변환기에 이름을 준다.
function add_sine(model, name, amplitude, bias, frequency_Hz, phase_rad, unit, with_solver)
add_block('simulink/Sources/Sine Wave', [model '/' name '_sl'], 'Amplitude', num2str(amplitude, 17), ...
    'Bias', num2str(bias, 17), 'Frequency', sprintf('2*pi*%.17g', frequency_Hz), 'Phase', num2str(phase_rad, 17), ...
    'SampleTime', '0');
add_block('nesl_utility/Simulink-PS Converter', [model '/' name], 'Unit', unit, 'FilteringAndDerivatives', 'zero');
add_line(model, get_param([model '/' name '_sl'], 'PortHandles').Outport(1), ports(model, name).Inport(1), ...
    'autorouting', 'on');
if with_solver
    solver = ['solver_' name];
    add_block('nesl_utility/Solver Configuration', [model '/' solver]);
    link(model, ports(model, solver).RConn(1), ports(model, name).RConn(1));
end
end

function add_outputs(model, source_ports)
for k = 1:numel(source_ports)
    converter = ['out' num2str(k) '_ps'];
    add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
    add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
    link(model, source_ports{k}, ports(model, converter).LConn(1));
    link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1));
end
end

function model = build_case(name)
model = ['discrete_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
load_system('simulink');
switch name
    case 'E1'
        add_source(model, 'Sources/PS Random Number', 'rnd', 'mean', '0.5', 'variance', '2', 'initial_seed', '0', ...
            'sample_time', '[0.1 0.03]');
        add_source(model, 'Sources/PS Uniform Random Number', 'uni', 'minimum', '-1', 'maximum', '3', ...
            'initial_seed', '7', 'sample_time', '[0.0731 0.0123]');
        add_source(model, 'Sources/PS Counter', 'cnt', 'sample_time', '[0.1 0.05]', 'init_val', '3', ...
            'reset_val', '1', 'max_val', '6');
        add_source(model, 'Sources/PS Repeating Sequence', 'rsd', 'y_init', '-1', 'offset', '0.13', ...
            'durations', '[0.2 0.3 0.1]', 'y_start', '[0 2 5]', 'y_end', '[1 4 -1]');
        add_source(model, 'Sources/PS Repeating Sequence', 'rsc', 'y_init', '-1', 'offset', '0.13', ...
            'sig_type', 'foundation.enum.SequenceSignalType.Continuous', ...
            'durations', '[0.2 0.3 0.1]', 'y_start', '[0 2 5]', 'y_end', '[1 4 -1]');
        sources = {'rnd', 'uni', 'cnt', 'rsd', 'rsc'};
        outputs = {};
        for k = 1:numel(sources)
            lag = ['lag_' sources{k}];
            add_ps(model, 'Linear Operators/PS Transfer Function', lag, 'T', '0.2', 'y0', '0');
            link(model, ports(model, sources{k}).RConn(1), ports(model, lag).LConn(1));
            outputs = [outputs, {ports(model, sources{k}).RConn(1), ports(model, lag).RConn(1)}]; %#ok<AGROW>
        end
        add_outputs(model, outputs);
    case 'E2'
        % 사인 원천과 외부 처음값의 경사는 Simulink 블록과 Simulink-PS 변환기(입력 도함수 0)로 넣는다.
        % 물리 신호 묶음에 PS Sine Wave가 있거나 외부 처음값이 PS Ramp이면 재설정 사건의 과도 초기화가
        % 수렴하지 못한다 (문제 기록 027 2.5).
        % 이어진 물리 신호 묶음 3개 (u 묶음, int_fall 묶음, leadlag 묶음)에 Solver Configuration을 하나씩 둔다.
        add_sine(model, 'u', 1, 0, 1, 0, '1', true);
        add_sine(model, 'trig', 1, 0, 3, 0.5, '1', false);
        add_ps(model, 'Sources/PS Step', 'step_up', 'step_time', '0.4123', 'initial_value', '0', 'final_value', '1');
        add_source(model, 'Sources/PS Step', 'step_down', 'step_time', '0.7111', 'initial_value', '1', 'final_value', '0');
        add_sine(model, 'cosine', 1, 0, 1, pi / 2, '1/s', false);
        add_sine(model, 'cosine2', 2, 0, 1, pi / 2, '1/s', false);
        add_sine(model, 'r_rise', 1, 0, 1.5, 0.3, '1', false);
        add_sine(model, 'r_either', 1, 0, 1.2, 0.2, '1', false);
        add_block('simulink/Sources/Ramp', [model '/ramp_ic_sl'], 'slope', '0.2', 'start', '0', 'InitialOutput', '0.5');
        add_block('nesl_utility/Simulink-PS Converter', [model '/ramp_ic'], 'FilteringAndDerivatives', 'zero');
        add_line(model, get_param([model '/ramp_ic_sl'], 'PortHandles').Outport(1), ports(model, 'ramp_ic').Inport(1), ...
            'autorouting', 'on');
        add_ps(model, 'Sources/PS Constant', 'one', 'constant', '1', 'constant_unit', '1/s');
        add_ps(model, 'Sources/PS Constant', 'ic_ll', 'constant', '0.4');
        add_sine(model, 'u_ll', 0.5, 1, 1, 0, '1', true);
        add_ps(model, 'Discrete/PS Asynchronous Sample & Hold', 'sh1', 'Y0', '-2');
        add_ps(model, 'Discrete/PS Asynchronous Sample & Hold', 'sh2', 'Y0', '0.25');
        add_ps(model, 'Linear Operators/PS Integrator', 'int_rise', 'reset_method', ...
            'foundation.enum.IntegratorResetSpec.Rising', 'initial_condition_spec', ...
            'foundation.enum.IntegratorICSpec.External');
        add_ps(model, 'Linear Operators/PS Integrator', 'int_fall', 'reset_method', ...
            'foundation.enum.IntegratorResetSpec.Falling', 'x0', '0.2', 'x0_unit', '1');
        add_ps(model, 'Linear Operators/PS Integrator', 'int_sat', 'reset_method', ...
            'foundation.enum.IntegratorResetSpec.Rising', 'saturation_spec', ...
            'foundation.enum.IntegratorSaturationSpec.Both', 'x0', '0', 'x0_unit', '1', ...
            'xu', '0.25', 'xu_unit', '1', 'xl', '-0.2', 'xl_unit', '1');
        add_ps(model, 'Linear Operators/PS Transfer Function', 'tf_lag', 'T', '0.3', 'reset_method', ...
            'foundation.enum.IntegratorResetSpec.Either', 'initial_condition_spec', ...
            'foundation.enum.IntegratorICSpec.External');
        add_ps(model, 'Linear Operators/PS Transfer Function', 'tf_ll', 'transfer_function_type', ...
            'foundation.enum.transfer_function_type.leadlag', 'T1', '0.5', 'T2', '0.2', ...
            'initial_condition_spec', 'foundation.enum.IntegratorICSpec.External');
        add_ps(model, 'Linear Operators/PS Transfer Function', 'tf_ll_int', 'transfer_function_type', ...
            'foundation.enum.transfer_function_type.leadlag', 'T1', '0.5', 'T2', '0.2', 'y0', '0.3');
        wires = {'u', 'sh1', 1; 'trig', 'sh1', 2; 'u', 'sh2', 1; 'step_up', 'sh2', 2; ...
            'cosine', 'int_rise', 1; 'r_rise', 'int_rise', 2; 'ramp_ic', 'int_rise', 3; ...
            'one', 'int_fall', 1; 'step_down', 'int_fall', 2; ...
            'cosine2', 'int_sat', 1; 'step_up', 'int_sat', 2; ...
            'u', 'tf_lag', 1; 'r_either', 'tf_lag', 2; 'ramp_ic', 'tf_lag', 3; ...
            'u_ll', 'tf_ll', 1; 'ic_ll', 'tf_ll', 2; 'u_ll', 'tf_ll_int', 1};
        for k = 1:size(wires, 1)
            link(model, ports(model, wires{k, 1}).RConn(1), ports(model, wires{k, 2}).LConn(wires{k, 3}));
        end
        names = {'sh1', 'sh2', 'int_rise', 'int_fall', 'int_sat', 'tf_lag', 'tf_ll', 'tf_ll_int'};
        outputs = cellfun(@(n) ports(model, n).RConn(1), names, 'UniformOutput', false);
        add_outputs(model, outputs);
    otherwise
        error('unknown discrete case %s', name);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
    'ExplicitSolverDiagnosticOptions', 'none', 'MaxConsecutiveMinStep', '100000');
end
