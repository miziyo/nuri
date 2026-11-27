function simscape_electrical(output_file)
% 작업 017b: 전기 회로망의 같은 정확도 속도 비교에 쓰는 Simscape 측정 (docs/timing-method.md).
% 사용: simscape_electrical()            -> benchmarks/data/simscape_electrical.csv
%       simscape_electrical(output_file) -> 번갈아 측정의 한 회차
%
% 문제 (Nuri 쪽 benchmarks/compare/electrical_work_precision.jl과 같은 회로, 같은 매개변수):
%   c21_pwl:          ARGESIM C21 다이오드 RLC 회로, 구간 선형 다이오드 (Vf 10 mV, Ron 5 Ohm, Goff 1 uS)
%   c21_shockley:     같은 회로, 지수 다이오드 (IS 1e-8 A, 방출 계수 N = 26 mV / (k 298.15 K / q))
%   rectifier:        반파 정류기. 5 V 50 Hz 사인 - 지수 다이오드 (IS 1e-12 A, N 1.8) - 1 kOhm || 10 uF
%   커패시터와 인덕터의 r, g는 0으로 둔다 (Simscape 기본값과 다름. Nuri도 0).
% 출력: 전류 센서와 전압 센서를 PS-Simulink 변환기와 Outport로 내보낸다. 기록 시각 101개 (Nuri와 같다).
% 정확도: scd = -log10(최대 상대 오차). 상대 오차는 출력 성분마다 최대 절대 오차를 기준해 최대 크기로 나눈 값이다.
%         기준해: benchmarks/data/electrical_*_reference.csv (자체 기준해, 문제 기록 017 1.12~1.17, 1.26).
% 풀이기: ode45 (Nuri DOPRI5와 비교), ode15s (Nuri BDF, NDF와 비교). 허용 오차 rtol = 10^-(3 + m/4), m = 4:2:32.
%         AbsTol = 1e-3 rtol. MaxStep은 기본값(auto).
% 시간: Fast Restart로 컴파일을 뺀 sim() 한 번의 벽시계 시간. 7번 재고 처음 2번을 버린 평균 [s].

script_folder = fileparts(mfilename('fullpath'));
data_folder = fullfile(script_folder, '..', 'data');
if nargin < 1
    output_file = fullfile(data_folder, 'simscape_electrical.csv');
end
problems = {
    struct('name', 'c21_pwl', 'build', @() build_c21('pwl'), 'reference', 'electrical_c21_pwl_reference.csv', 'columns', [2 3], 'stop_s', 500e-6)
    struct('name', 'c21_shockley', 'build', @() build_c21('exp'), 'reference', 'electrical_c21_shockley_full_reference.csv', 'columns', [2 3], 'stop_s', 500e-6)
    struct('name', 'rectifier', 'build', @build_rectifier, 'reference', 'electrical_rectifier_reference.csv', 'columns', 2, 'stop_s', 40e-3)
    };
if strcmp(output_file, 'reference')
    write_full_records(problems, data_folder);
    return
end
record_count = 101;
file_id = fopen(output_file, 'w');
fprintf(file_id, 'problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s\n');
for p = 1:numel(problems)
    problem = problems{p};
    model = problem.build();
    reference = readmatrix(fullfile(data_folder, problem.reference));
    times = linspace(0, problem.stop_s, record_count);
    % 기준해의 기록 간격은 끝 시각 / (행 수 - 1)이다. 101개 기록 시각은 그 격자의 행이다.
    stride = (size(reference, 1) - 1) / (record_count - 1);
    rows = 1 + round((0:record_count - 1) * stride);
    set_param(model, 'StopTime', num2str(problem.stop_s, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
        'OutputTimes', sprintf('linspace(0, %.17g, %d)', problem.stop_s, record_count));
    for solver = {'ode45', 'ode15s'}
        for m = 4:2:32
            rtol = 10^(-(3 + m / 4));
            atol = rtol * 1e-3;
            try
                [out, elapsed_s] = timed_sim(model, solver{1}, rtol, atol);
                values = out.yout;
                if size(values, 1) ~= record_count || any(abs(out.tout(:) - times(:)) > 1e-12 * problem.stop_s)
                    scd = NaN;
                else
                    worst = 0;
                    for k = 1:numel(problem.columns)
                        column = problem.columns(k);
                        scale = max(abs(reference(:, column)));
                        error = max(abs(values(:, k) - reference(rows, column)));
                        worst = max(worst, error / scale);
                    end
                    scd = -log10(worst);
                end
            catch exception
                fprintf('%s %s %.1e: %s\n', problem.name, solver{1}, rtol, exception.message);
                scd = NaN;
                elapsed_s = NaN;
            end
            fprintf(file_id, '%s,%s,%.6e,%.6e,%.4f,0,0,0,%.6e\n', problem.name, solver{1}, rtol, atol, scd, elapsed_s);
        end
    end
    close_system(model, 0);
end
fclose(file_id);
end

% simscape_electrical('reference'): 기준해와 같은 기록 시각(5001개, 4001개)의 Simscape 결과를 쓴다.
% 파일: benchmarks/data/simscape_electrical_<문제>.csv. 열: t [s], 출력 (C21: 전류 [A], 전압 [V]; 정류기: 전압 [V]).
% 풀이기: ode45, RelTol 1e-10, AbsTol 1e-13 (이 측정의 가장 정확한 쪽).
function write_full_records(problems, data_folder)
for p = 1:numel(problems)
    problem = problems{p};
    model = problem.build();
    reference = readmatrix(fullfile(data_folder, problem.reference));
    record_count = size(reference, 1);
    set_param(model, 'StopTime', num2str(problem.stop_s, 17), 'Solver', 'ode45', 'RelTol', '1e-10', ...
        'AbsTol', '1e-13', 'OutputOption', 'SpecifiedOutputTimes', ...
        'OutputTimes', sprintf('linspace(0, %.17g, %d)', problem.stop_s, record_count));
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(data_folder, ['simscape_electrical_' problem.name '.csv']), 'w');
    if size(data, 2) == 3
        fprintf(file_id, 't_s,current_A,voltage_V\n');
        fprintf(file_id, '%.17e,%.17e,%.17e\n', data');
    else
        fprintf(file_id, 't_s,voltage_V\n');
        fprintf(file_id, '%.17e,%.17e\n', data');
    end
    fclose(file_id);
    close_system(model, 0);
end
end

function [out, elapsed_s] = timed_sim(model, solver, rtol, atol)
set_param(model, 'FastRestart', 'off');
set_param(model, 'Solver', solver, 'RelTol', num2str(rtol), 'AbsTol', num2str(atol), 'FastRestart', 'on');
out = sim(model);
run_s = zeros(1, 7);
for run = 1:7
    timer = tic;
    sim(model);
    run_s(run) = toc(timer);
end
elapsed_s = mean(run_s(3:7));
set_param(model, 'FastRestart', 'off');
end

function model = new_electrical_model(model)
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('fl_lib');
load_system('ee_lib');
load_system('nesl_utility');
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
set_param(model, 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
    'SaveTime', 'on', 'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SimscapeLogType', 'none', 'ExplicitSolverDiagnosticOptions', 'none');
end

% 센서 출력 하나를 PS-Simulink 변환기와 Outport로 내보낸다.
function add_output(model, sensor, port_number)
converter = [sensor '_out'];
outport = [sensor '_port'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
add_block('simulink/Sinks/Out1', [model '/' outport], 'Port', num2str(port_number));
h = @(name) get_param([model '/' name], 'PortHandles');
add_line(model, h(sensor).RConn(1), h(converter).LConn(1));
add_line(model, h(converter).Outport(1), h(outport).Inport(1));
end

function model = build_c21(diode_kind)
% u0 = -sin(2 pi f t), f = 150 kHz - R1 1 kOhm - L 25.3 uH - 전류 센서 - 마디 A.
% 마디 A - R2 20 Ohm - C 100 nF - 접지. 마디 A - 다이오드(양극) - 접지(음극). 전압 센서는 C 양단.
model = new_electrical_model(['c21_' diode_kind]);
add_block('fl_lib/Electrical/Electrical Sources/AC Voltage Source', [model '/u0'], 'amp', '1', 'shift', '180', 'frequency', '0.15e6');
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R1'], 'R', '1e3');
add_block('fl_lib/Electrical/Electrical Elements/Inductor', [model '/L'], 'l', '25.3e-6', 'r', '0', 'g', '0', ...
    'i_L_specify', 'on', 'i_L_priority', 'High', 'i_L', '0');
add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', [model '/iL']);
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R2'], 'R', '20');
add_block('fl_lib/Electrical/Electrical Elements/Capacitor', [model '/C'], 'c', '100e-9', 'r', '0', 'g', '0', ...
    'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', [model '/uC']);
diode_path = ['ee_lib/Semiconductors &' newline 'Converters/Diode'];
add_block(diode_path, [model '/D']);
if strcmp(diode_kind, 'pwl')
    set_param([model '/D'], 'ModelType', 'ee.enum.diode.modelType.pwl', 'Vf', '0.01', 'Ron', '5', 'Goff', '1e-6');
else
    % V_T = k T / q, 측정 온도 25 degC. U_T = 26 mV가 되도록 방출 계수 N을 정한다.
    vt = 1.380649e-23 * 298.15 / 1.602176634e-19;
    set_param([model '/D'], 'ModelType', 'ee.enum.diode.modelType.exponential', ...
        'prmExp', 'ee.enum.diode.expParam.useIsN', 'IS', '1e-8', 'ec', num2str(26e-3 / vt, 17), 'RS', '0');
end
h = @(name) get_param([model '/' name], 'PortHandles');
add_line(model, h('u0').LConn(1), h('R1').LConn(1));
add_line(model, h('R1').RConn(1), h('L').LConn(1));
add_line(model, h('L').RConn(1), h('iL').LConn(1));
add_line(model, h('iL').RConn(2), h('R2').LConn(1));
add_line(model, h('R2').RConn(1), h('C').LConn(1));
add_line(model, h('C').RConn(1), h('Ground').LConn(1));
add_line(model, h('u0').RConn(1), h('Ground').LConn(1));
add_line(model, h('iL').RConn(2), h('D').LConn(1));
add_line(model, h('D').RConn(1), h('Ground').LConn(1));
add_line(model, h('uC').LConn(1), h('C').LConn(1));
add_line(model, h('uC').RConn(2), h('Ground').LConn(1));
add_line(model, h('Solver').RConn(1), h('Ground').LConn(1));
add_output(model, 'iL', 1);
add_output(model, 'uC', 2);
end

function model = build_rectifier()
model = new_electrical_model('rectifier');
add_block('fl_lib/Electrical/Electrical Sources/AC Voltage Source', [model '/V'], 'amp', '5', 'shift', '0', 'frequency', '50');
diode_path = ['ee_lib/Semiconductors &' newline 'Converters/Diode'];
add_block(diode_path, [model '/D']);
set_param([model '/D'], 'ModelType', 'ee.enum.diode.modelType.exponential', ...
    'prmExp', 'ee.enum.diode.expParam.useIsN', 'IS', '1e-12', 'ec', '1.8', 'RS', '0');
add_block('fl_lib/Electrical/Electrical Elements/Resistor', [model '/R'], 'R', '1e3');
add_block('fl_lib/Electrical/Electrical Elements/Capacitor', [model '/C'], 'c', '10e-6', 'r', '0', 'g', '0', ...
    'vc_specify', 'on', 'vc_priority', 'High', 'vc', '0');
add_block('fl_lib/Electrical/Electrical Sensors/Voltage Sensor', [model '/uC']);
h = @(name) get_param([model '/' name], 'PortHandles');
add_line(model, h('V').LConn(1), h('D').LConn(1));
add_line(model, h('D').RConn(1), h('R').LConn(1));
add_line(model, h('D').RConn(1), h('C').LConn(1));
add_line(model, h('R').RConn(1), h('Ground').LConn(1));
add_line(model, h('C').RConn(1), h('Ground').LConn(1));
add_line(model, h('V').RConn(1), h('Ground').LConn(1));
add_line(model, h('uC').LConn(1), h('C').LConn(1));
add_line(model, h('uC').RConn(2), h('Ground').LConn(1));
add_line(model, h('Solver').RConn(1), h('Ground').LConn(1));
add_output(model, 'uC', 1);
end
