function model = simscape_signal(output_folder, build_name)
% 작업 026: Simscape Foundation 물리 신호 블록(스칼라)의 시험 모델 P1~P4를 풀어 CSV로 쓴다.
% 사용: simscape_signal()              -> benchmarks/data/simscape_signal_<이름>.csv
%       simscape_signal(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_signal([], 'P2') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/026-signal/signal_prototype.jl의 build_p1 ~ build_p4와 같은 블록, 같은 매개변수):
%   P1 (1 s, 정적): 원천 (Constant, Step, Ramp, Sine Wave)과 함수 (Add, Subtract, Bias, Gain, Product, Divide,
%      Math Function 11가지, Signal Specification, Terminator). 출력 16개.
%   P2 (2 s): Integrator, Transfer Function (lag, leadlag), State-Space, 포화 Integrator. 출력 5개.
%   P3 (2 s): Abs, Sign, Max, Min, Saturation, Dead Zone, Switch, Floor, Ceil, Round, Fix의 출력을 각각 적분한다. 출력 11개.
%   P4 (3 s): 제어 전압원 - 1 kOhm - 1 mF - 기준, 전압 센서. PI 제어 (4 e + z, dz/dt = 20 e)와 Saturation (+-12 V).
%      출력 [전압 센서, 포화 출력, 적분기].
% 출력 CSV 열: t, 출력들. 기록 시각 101개. 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'P1', 1; 'P2', 2; 'P3', 2; 'P4', 3};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_signal_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, output_labels(name)], ','));
    fprintf(file_id, [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function labels = output_labels(name)
math = {'sin', 'cos', 'exp', 'log', 'pow10', 'log10', 'square', 'sqrt', 'reciprocal', 'tanh', 'pow'};
switch name
    case 'P1'
        labels = [{'y1', 'y2', 'y3', 'y4'}, strcat('m_', math), {'y16'}];
    case 'P2'
        labels = {'o1', 'o2', 'o3', 'o4', 'o5'};
    case 'P3'
        labels = strcat('int_', {'abs', 'sign', 'max', 'min', 'saturation', 'dead_zone', 'switch', 'floor', 'ceil', 'round', 'fix'});
    case 'P4'
        labels = {'net', 'sat', 'z'};
end
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function add_ps(model, library_path, name, varargin)
add_block(['fl_lib/Physical Signals/' library_path], [model '/' name], varargin{:});
end

% 블록 출력(RConn(1))을 블록 입력 LConn(port)에 잇는다.
function wire(model, from, to, port)
if nargin < 4
    port = 1;
end
add_line(model, ports(model, from).RConn(1), ports(model, to).LConn(port), 'autorouting', 'on');
end

% 서로 이어지지 않은 물리 신호 묶음마다 Solver Configuration이 하나씩 있어야 한다.
function extra_solver(model, solver_name, block)
add_block('nesl_utility/Solver Configuration', [model '/' solver_name]);
add_line(model, ports(model, solver_name).RConn(1), ports(model, block).RConn(1), 'autorouting', 'on');
end

function sine(model, name, amplitude, bias, frequency_Hz, phase_rad)
add_ps(model, 'Sources/PS Sine Wave', name, 'amplitude', num2str(amplitude, 17), 'bias', num2str(bias, 17), ...
    'frequency_SI', num2str(frequency_Hz, 17), 'phase', num2str(phase_rad, 17));
end

function add_outputs(model, sources)
for k = 1:numel(sources)
    converter = ['out' num2str(k) '_ps'];
    add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
    add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
    add_line(model, ports(model, sources{k}).RConn(1), ports(model, converter).LConn(1), 'autorouting', 'on');
    add_line(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1), 'autorouting', 'on');
end
end

function model = build_case(name)
model = ['signal_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
switch name
    case 'P1'
        add_ps(model, 'Sources/PS Step', 'step', 'step_time', '0.2372', 'initial_value', '1', 'final_value', '3');
        add_ps(model, 'Sources/PS Ramp', 'ramp', 'slope', '2', 'start_time', '0.1013', 'initial_output', '0.5');
        sine(model, 'sine', 2, 0.5, 1.5, 0.3);
        add_ps(model, 'Sources/PS Constant', 'const', 'constant', '0.7');
        add_ps(model, 'Sources/PS Constant', 'two', 'constant', '2');
        sine(model, 'w', 0.5, 1.5, 1, 0);
        add_ps(model, 'Functions/PS Add', 'y1'); wire(model, 'step', 'y1', 1); wire(model, 'ramp', 'y1', 2);
        add_ps(model, 'Functions/PS Subtract', 'y2'); wire(model, 'sine', 'y2', 1); wire(model, 'const', 'y2', 2);
        add_ps(model, 'Functions/PS Gain', 'gain', 'gain', '-3'); wire(model, 'sine', 'gain');
        add_ps(model, 'Functions/PS Bias', 'y3', 'bias', '1.25'); wire(model, 'gain', 'y3');
        add_ps(model, 'Functions/PS Product', 'prod'); wire(model, 'sine', 'prod', 1); wire(model, 'ramp', 'prod', 2);
        add_ps(model, 'Functions/PS Add', 'den'); wire(model, 'two', 'den', 1); wire(model, 'step', 'den', 2);
        add_ps(model, 'Functions/PS Divide', 'y4'); wire(model, 'prod', 'y4', 1); wire(model, 'den', 'y4', 2);
        math = {'sin', 'cos', 'exp', 'log', 'pow10', 'log10', 'square', 'sqrt', 'reciprocal', 'tanh', 'pow'};
        sources = {'y1', 'y2', 'y3', 'y4'};
        for k = 1:numel(math)
            block = ['m_' math{k}];
            add_ps(model, 'Functions/PS Math Function', block, 'fcn_choice', ['foundation.enum.math_function.' math{k}]);
            if strcmp(math{k}, 'pow')
                set_param([model '/' block], 'v', '1.7');
            end
            wire(model, 'w', block);
            sources{end + 1} = block; %#ok<AGROW>
        end
        add_ps(model, 'Utilities/PS Signal Specification', 'y16'); wire(model, 'sine', 'y16');
        add_ps(model, 'Sinks/PS Terminator', 'term'); wire(model, 'ramp', 'term');
        sources{end + 1} = 'y16';
        add_line(model, ports(model, 'Solver').RConn(1), ports(model, 'y1').RConn(1), 'autorouting', 'on');
        extra_solver(model, 'Solver2', 'w');
    case 'P2'
        sine(model, 's1', 1.3, 0, 0.75, 0);
        add_ps(model, 'Sources/PS Step', 'step', 'step_time', '0.4123', 'initial_value', '0', 'final_value', '1');
        sine(model, 's2', 3, -0.6, 1.25, 0);
        add_ps(model, 'Linear Operators/PS Integrator', 'o1', 'x0', '0.2'); wire(model, 's1', 'o1');
        add_ps(model, 'Linear Operators/PS Transfer Function', 'o2', 'transfer_function_type', ...
            'foundation.enum.transfer_function_type.lag', 'T', '0.3', 'y0', '0.1'); wire(model, 'step', 'o2');
        add_ps(model, 'Linear Operators/PS Transfer Function', 'o3', 'transfer_function_type', ...
            'foundation.enum.transfer_function_type.leadlag', 'T1', '0.5', 'T2', '0.2', 'y0', '0.05'); wire(model, 's1', 'o3');
        add_ps(model, 'Linear Operators/PS State-Space', 'o4', 'A', '[0, 1; -4, -0.8]', 'B', '[0; 1]', 'C', '[1, 0]', ...
            'D', '0.5', 'E', '[1, 0; 0, 2]', 'x0', '[0.1; -0.2]'); wire(model, 'step', 'o4');
        add_ps(model, 'Linear Operators/PS Integrator', 'o5', 'saturation_spec', 'foundation.enum.IntegratorSaturationSpec.Both', ...
            'x0', '0', 'xu', '0.4', 'xl', '-0.3'); wire(model, 's2', 'o5');
        sources = {'o1', 'o2', 'o3', 'o4', 'o5'};
        add_line(model, ports(model, 'Solver').RConn(1), ports(model, 'o1').RConn(1), 'autorouting', 'on');
        extra_solver(model, 'Solver2', 'o2');
        extra_solver(model, 'Solver3', 'o5');
    case 'P3'
        sine(model, 'u', 1.65, 0.3, 1, 0.2);
        sine(model, 'v', 0.9, 0, 1.6, 1.0);
        add_ps(model, 'Sources/PS Constant', 'c', 'constant', '-0.25');
        add_ps(model, 'Nonlinear Operators/PS Abs', 'abs'); wire(model, 'u', 'abs');
        add_ps(model, 'Nonlinear Operators/PS Sign', 'sign'); wire(model, 'u', 'sign');
        add_ps(model, 'Nonlinear Operators/PS Max', 'max'); wire(model, 'u', 'max', 1); wire(model, 'v', 'max', 2);
        add_ps(model, 'Nonlinear Operators/PS Min', 'min'); wire(model, 'u', 'min', 1); wire(model, 'v', 'min', 2);
        add_ps(model, 'Nonlinear Operators/PS Saturation', 'saturation', 'upper_limit', '0.8', 'lower_limit', '-0.6');
        wire(model, 'u', 'saturation');
        add_ps(model, 'Nonlinear Operators/PS Dead Zone', 'dead_zone', 'upper_limit', '0.5', 'lower_limit', '-0.4');
        wire(model, 'u', 'dead_zone');
        add_ps(model, 'Nonlinear Operators/PS Switch', 'switch', 'Threshold', '0.1');
        wire(model, 'u', 'switch', 1); wire(model, 'v', 'switch', 2); wire(model, 'c', 'switch', 3);
        for kind = {'Floor', 'Ceil', 'Round', 'Fix'}
            block = lower(kind{1});
            add_ps(model, ['Nonlinear Operators/PS ' kind{1}], block); wire(model, 'u', block);
        end
        names = {'abs', 'sign', 'max', 'min', 'saturation', 'dead_zone', 'switch', 'floor', 'ceil', 'round', 'fix'};
        sources = {};
        for k = 1:numel(names)
            block = ['int_' names{k}];
            add_ps(model, 'Linear Operators/PS Integrator', block, 'x0', '0');
            wire(model, names{k}, block);
            sources{end + 1} = block; %#ok<AGROW>
        end
        add_line(model, ports(model, 'Solver').RConn(1), ports(model, 'int_abs').RConn(1), 'autorouting', 'on');
    case 'P4'
        add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/ERef']);
        add_block('fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', [model '/Source']);
        add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R'], 'R', '1e3');
        add_block('fl_lib/Electrical/Electrical Elements/Capacitor', [model '/C'], 'c', '1e-3', 'r', '0', 'g', '0');
        add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', [model '/Sensor']);
        eref = ports(model, 'ERef').LConn(1);
        source = ports(model, 'Source'); r = ports(model, 'R'); c = ports(model, 'C'); sensor = ports(model, 'Sensor');
        % 제어 전압원: LConn(1) = +, RConn(1) = 신호 입력, RConn(2) = - (연결 시험과 결과의 부호로 확인).
        % 전압 센서: LConn(1) = +, RConn(1) = 신호, RConn(2) = -.
        add_line(model, source.LConn(1), r.LConn(1), 'autorouting', 'on');
        add_line(model, source.RConn(2), eref, 'autorouting', 'on');
        add_line(model, r.RConn(1), c.LConn(1), 'autorouting', 'on');
        add_line(model, c.RConn(1), eref, 'autorouting', 'on');
        add_line(model, sensor.LConn(1), c.LConn(1), 'autorouting', 'on');
        add_line(model, sensor.RConn(2), eref, 'autorouting', 'on');
        add_line(model, ports(model, 'Solver').RConn(1), eref, 'autorouting', 'on');
        % 물리 신호 단위: 설정값과 오차는 V, 적분 이득은 1/s (적분기 출력 V), 포화 한계는 V.
        add_ps(model, 'Sources/PS Step', 'setpoint', 'step_time', '0.05', 'initial_value', '0', 'final_value', '5', ...
            'initial_value_unit', 'V', 'final_value_unit', 'V');
        add_ps(model, 'Functions/PS Subtract', 'error'); wire(model, 'setpoint', 'error', 1);
        add_line(model, sensor.RConn(1), ports(model, 'error').LConn(2), 'autorouting', 'on');
        add_ps(model, 'Functions/PS Gain', 'kp', 'gain', '4'); wire(model, 'error', 'kp');
        add_ps(model, 'Functions/PS Gain', 'ki', 'gain', '20', 'gain_unit', '1/s'); wire(model, 'error', 'ki');
        add_ps(model, 'Linear Operators/PS Integrator', 'z', 'x0', '0', 'x0_unit', 'V'); wire(model, 'ki', 'z');
        add_ps(model, 'Functions/PS Add', 'sum'); wire(model, 'kp', 'sum', 1); wire(model, 'z', 'sum', 2);
        add_ps(model, 'Nonlinear Operators/PS Saturation', 'sat', 'upper_limit', '12', 'lower_limit', '-12', ...
            'upper_limit_unit', 'V', 'lower_limit_unit', 'V');
        wire(model, 'sum', 'sat');
        add_line(model, ports(model, 'sat').RConn(1), source.RConn(1), 'autorouting', 'on');
        add_block('nesl_utility/PS-Simulink Converter', [model '/out1_ps']);
        add_block('simulink/Sinks/Out1', [model '/out1'], 'Port', '1');
        add_line(model, sensor.RConn(1), ports(model, 'out1_ps').LConn(1), 'autorouting', 'on');
        add_line(model, ports(model, 'out1_ps').Outport(1), ports(model, 'out1').Inport(1), 'autorouting', 'on');
        for k = 2:3
            labels = {'', 'sat', 'z'};
            converter = ['out' num2str(k) '_ps'];
            add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
            add_block('simulink/Sinks/Out1', [model '/out' num2str(k)], 'Port', num2str(k));
            add_line(model, ports(model, labels{k}).RConn(1), ports(model, converter).LConn(1), 'autorouting', 'on');
            add_line(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(k)]).Inport(1), 'autorouting', 'on');
        end
        sources = {};
    otherwise
        error('unknown signal case %s', name);
end
add_outputs(model, sources);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end
