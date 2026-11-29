function model = simscape_delay(output_folder, build_name)
% 작업 027a: Simscape Foundation 물리 신호의 지연과 주기 추정기 시험 모델 D1, D2를 풀어 CSV로 쓴다.
% 사용: simscape_delay()              -> benchmarks/data/simscape_delay_<이름>.csv
%       simscape_delay(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_delay([], 'D1') -> 풀지 않고 모델 이름만 돌려준다 (속도 비교용)
% 모델 (prototypes/027-delay/delay_prototype.jl의 build_d1, build_d2와 같은 블록, 같은 매개변수):
%   D1 (3 s): u = Sine (A 1, bias 0.3, 1.3 Hz, phase 0.4). Constant Delay (0.23 s, history 0.5)(u),
%      Variable Delay (MaxDelayTime 1 s)(u, d = Sine (A 0.1, bias 0.15 s, 0.5 Hz), history = Ramp (기울기 2, 처음 0.5)),
%      Constant Offset, RMS, Harmonic (Amplitude, Phase), Harmonic (Real, Imaginary) 추정기 (f0 1.3 Hz, n 1).
%      출력 8개: 지연, 가변 지연, offset, rms, A, phase, Re, Im.
%   D2 (2 s): dx/dt = 1 - 2 y, y = Constant Delay (x; 0.21 s, history 0.5), x(0) = 0. 출력 [x, y].
%   D3 (2.5 s): Step (0.3123 s, 0 -> 1) -> Constant Delay (0.2537 s, history -0.5) -> Integrator (x0 0);
%      Variable Delay (MaxDelayTime 1 s)(sin(2 pi 1.7 t), d = 0.5 - 0.48 cos(2 pi t) s, history = Ramp (기울기 -1, 처음 0.3));
%      u = 0.2 + sin(2 pi 1.1 t) + 0.3 sin(2 pi 2.2 t + 0.7) + 0.02 sin(2 pi 3.3 t + 1.1)의
%      Harmonic (Amplitude, Phase) n = 2, n = 3 (amplMin 0.05), Harmonic (Real, Imaginary) n = 2 (f0 1.1 Hz).
%      출력 9개: 지연, 적분, 가변 지연, A2, phase2, A3, phase3, Re2, Im2.
% 풀이기: ode15s, RelTol 1e-6, AbsTol 1e-9 (더 엄격하면 Simscape가 지연 메모리 부족 오류로 멈춘다,
% docs/problems/027-signal-delays-discrete.md). 기록 시각 101개.

model = '';
if nargin >= 2
    model = build_case(build_name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'D1', 3; 'D2', 2; 'D3', 2.5};
labels = {'t_s,delay,vdelay,offset,rms,amplitude,phase,real,imag', 't_s,x,y', ...
    't_s,delay,integral,vdelay,amplitude2,phase2,amplitude3,phase3,real2,imag2'};
for k = 1:size(cases, 1)
    name = cases{k, 1};
    stop_s = cases{k, 2};
    model = build_case(name);
    set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', '1e-6', 'AbsTol', '1e-9', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', sprintf('linspace(0, %.17g, 101)', stop_s));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_delay_' name '.csv']), 'w');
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
model = ['delay_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
switch name
    case 'D1'
        add_ps(model, 'Sources/PS Sine Wave', 'u', 'amplitude', '1', 'bias', '0.3', 'frequency_SI', '1.3', 'phase', '0.4');
        add_ps(model, 'Sources/PS Sine Wave', 'd', 'amplitude', '0.1', 'amplitude_unit', 's', 'bias', '0.15', ...
            'bias_unit', 's', 'frequency_SI', '0.5');
        add_ps(model, 'Sources/PS Ramp', 'hist', 'slope', '2', 'start_time', '0', 'initial_output', '0.5');
        add_ps(model, 'Delays/PS Constant Delay', 'delay', 'DelayTime', '0.23', 'InputHistory', '0.5');
        add_ps(model, 'Delays/PS Variable Delay', 'vdelay', 'MaxDelayTime', '1');
        add_ps(model, 'Periodic Operators/PS Constant Offset Estimator', 'offset', 'f0', '1.3');
        add_ps(model, 'Periodic Operators/PS RMS Estimator', 'rms', 'f0', '1.3');
        add_ps(model, 'Periodic Operators/PS Harmonic Estimator (Amplitude, Phase)', 'ampphase', 'f0', '1.3', 'n', '1');
        add_ps(model, 'Periodic Operators/PS Harmonic Estimator (Real, Imaginary)', 'reim', 'f0', '1.3', 'n', '1');
        u = ports(model, 'u').RConn(1);
        for block = {'delay', 'offset', 'rms', 'ampphase', 'reim'}
            link(model, u, ports(model, block{1}).LConn(1));
        end
        % 가변 지연 포트: LConn(1) = U, LConn(2) = DelayTime, LConn(3) = InputHistory.
        vd = ports(model, 'vdelay');
        link(model, u, vd.LConn(1));
        link(model, ports(model, 'd').RConn(1), vd.LConn(2));
        link(model, ports(model, 'hist').RConn(1), vd.LConn(3));
        link(model, ports(model, 'Solver').RConn(1), u);
        ap = ports(model, 'ampphase'); ri = ports(model, 'reim');
        add_outputs(model, {ports(model, 'delay').RConn(1), vd.RConn(1), ports(model, 'offset').RConn(1), ...
            ports(model, 'rms').RConn(1), ap.RConn(1), ap.RConn(2), ri.RConn(1), ri.RConn(2)});
    case 'D2'
        add_ps(model, 'Sources/PS Constant', 'one', 'constant', '1', 'constant_unit', '1/s');
        add_ps(model, 'Linear Operators/PS Integrator', 'x', 'x0', '0', 'x0_unit', '1');
        add_ps(model, 'Delays/PS Constant Delay', 'y', 'DelayTime', '0.21', 'InputHistory', '0.5');
        add_ps(model, 'Functions/PS Gain', 'twice', 'gain', '2', 'gain_unit', '1/s');  % 단위: x는 1, dx/dt는 1/s
        add_ps(model, 'Functions/PS Subtract', 'err');
        % 되먹임 고리에는 신호 형식(크기 1, 단위 1)을 정하는 블록이 하나 있어야 한다 (Simscape 컴파일 규칙).
        add_block(sprintf('fl_lib/Physical Signals/Utilities/PS Signal\nSpecification'), [model '/spec']);
        link(model, ports(model, 'x').RConn(1), ports(model, 'spec').LConn(1));
        link(model, ports(model, 'spec').RConn(1), ports(model, 'y').LConn(1));
        link(model, ports(model, 'y').RConn(1), ports(model, 'twice').LConn(1));
        link(model, ports(model, 'one').RConn(1), ports(model, 'err').LConn(1));
        link(model, ports(model, 'twice').RConn(1), ports(model, 'err').LConn(2));
        link(model, ports(model, 'err').RConn(1), ports(model, 'x').LConn(1));
        link(model, ports(model, 'Solver').RConn(1), ports(model, 'one').RConn(1));
        add_outputs(model, {ports(model, 'x').RConn(1), ports(model, 'y').RConn(1)});
    case 'D3'
        add_ps(model, 'Sources/PS Step', 'step', 'step_time', '0.3123', 'initial_value', '0', 'final_value', '1');
        add_ps(model, 'Delays/PS Constant Delay', 'delay', 'DelayTime', '0.2537', 'InputHistory', '-0.5');
        add_ps(model, 'Linear Operators/PS Integrator', 'integral', 'x0', '0', 'x0_unit', 's');
        link(model, ports(model, 'step').RConn(1), ports(model, 'delay').LConn(1));
        link(model, ports(model, 'delay').RConn(1), ports(model, 'integral').LConn(1));
        link(model, ports(model, 'Solver').RConn(1), ports(model, 'step').RConn(1));
        add_ps(model, 'Sources/PS Sine Wave', 'v', 'amplitude', '1', 'frequency_SI', '1.7');
        add_ps(model, 'Sources/PS Sine Wave', 'd', 'amplitude', '0.48', 'amplitude_unit', 's', 'bias', '0.5', ...
            'bias_unit', 's', 'frequency_SI', '1', 'phase', '-pi/2');
        add_ps(model, 'Sources/PS Ramp', 'hist', 'slope', '-1', 'start_time', '0', 'initial_output', '0.3');
        add_ps(model, 'Delays/PS Variable Delay', 'vdelay', 'MaxDelayTime', '1');
        vd = ports(model, 'vdelay');
        link(model, ports(model, 'v').RConn(1), vd.LConn(1));
        link(model, ports(model, 'd').RConn(1), vd.LConn(2));
        link(model, ports(model, 'hist').RConn(1), vd.LConn(3));
        % 서로 이어지지 않은 물리 신호 묶음마다 Solver Configuration이 하나씩 있어야 한다.
        add_block('nesl_utility/Solver Configuration', [model '/Solver2']);
        add_block('nesl_utility/Solver Configuration', [model '/Solver3']);
        link(model, ports(model, 'Solver2').RConn(1), ports(model, 'v').RConn(1));
        add_ps(model, 'Sources/PS Sine Wave', 'h1', 'amplitude', '1', 'bias', '0.2', 'frequency_SI', '1.1');
        add_ps(model, 'Sources/PS Sine Wave', 'h2', 'amplitude', '0.3', 'frequency_SI', '2.2', 'phase', '0.7');
        add_ps(model, 'Sources/PS Sine Wave', 'h3', 'amplitude', '0.02', 'frequency_SI', '3.3', 'phase', '1.1');
        add_ps(model, 'Functions/PS Add', 'sum12');
        add_ps(model, 'Functions/PS Add', 'u');
        link(model, ports(model, 'h1').RConn(1), ports(model, 'sum12').LConn(1));
        link(model, ports(model, 'h2').RConn(1), ports(model, 'sum12').LConn(2));
        link(model, ports(model, 'sum12').RConn(1), ports(model, 'u').LConn(1));
        link(model, ports(model, 'h3').RConn(1), ports(model, 'u').LConn(2));
        add_ps(model, 'Periodic Operators/PS Harmonic Estimator (Amplitude, Phase)', 'ap2', 'f0', '1.1', 'n', '2');
        add_ps(model, 'Periodic Operators/PS Harmonic Estimator (Amplitude, Phase)', 'ap3', 'f0', '1.1', 'n', '3', ...
            'amplMin', '0.05');
        add_ps(model, 'Periodic Operators/PS Harmonic Estimator (Real, Imaginary)', 'ri2', 'f0', '1.1', 'n', '2');
        u = ports(model, 'u').RConn(1);
        link(model, ports(model, 'Solver3').RConn(1), u);
        for block = {'ap2', 'ap3', 'ri2'}
            link(model, u, ports(model, block{1}).LConn(1));
        end
        ap2 = ports(model, 'ap2'); ap3 = ports(model, 'ap3'); ri2 = ports(model, 'ri2');
        add_outputs(model, {ports(model, 'delay').RConn(1), ports(model, 'integral').RConn(1), vd.RConn(1), ...
            ap2.RConn(1), ap2.RConn(2), ap3.RConn(1), ap3.RConn(2), ri2.RConn(1), ri2.RConn(2)});
    otherwise
        error('unknown delay case %s', name);
end
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none', ...
    'ExplicitSolverDiagnosticOptions', 'none', 'MaxConsecutiveMinStep', '100000');
end
