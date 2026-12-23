function tools = simscape_record_tools()
% 작업 173 이후의 Simscape 비교 스크립트가 함께 쓰는 도구다. 함수 핸들을 모은 구조체를 돌려준다.
%   tools.run(prefix, names, build, folder, selected, factor): 사례마다 모델을 만들어 풀고 CSV로 쓴다.
%   tools.model(prefix, name, build, factor): 모델만 만들고 이름을 돌려준다 (열린 채로 둔다).
%   그 밖의 핸들은 자주 쓰는 블록 하나 (또는 여럿)의 표를 돌려준다.
%
% build(name)은 구조체를 돌려준다:
%   blocks: 블록 표 (열 셀). 줄 하나는 {이름, 라이브러리 경로, {매개변수, 값, ...}, {포트, 절점, ...}}다.
%   stop_s, steps: 끝 시각과 기록 구간 수. 기록 시각은 linspace(0, stop_s, steps + 1)이다.
%   options (선택): set_param에 줄 풀이기 설정 {이름, 값, ...}. 기본값 뒤에 적용한다.
%   prepare (선택): 다 만든 모델의 이름을 받아 마지막으로 손보는 함수 핸들 (예: 고장 넣기).
% 포트 'L1'은 LConn(1), 'R2'는 RConn(2)다. 절점 이름의 뜻:
%   'y3' 또는 'y3@단위': 출력 3번 (물리 신호). 'ground': 전기 접지. 'mground', 'rground', 'tground', 'tank': 기계 (병진, 회전), 열, 유체 기준점 (블록은 따로 넣는다).
% 라이브러리 경로의 '~'는 줄바꿈이다.
%
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12, 가변 걸음 (최대 stop/4000). Simscape 지역 풀이기는 쓰지 않는다.
% 계산 시간: 같은 모델을 빠른 재시작으로 한 번 더 풀어 잰다. 이때 최대 걸음은 Simulink 자동값 (auto)이다.
% 기록과의 최대 상대 차이도 함께 적는다. 스레드는 하나다. 환경 변수 NURI_SPEED_LOG가 있으면 그 파일에 줄을 더한다.
tools.run = @run_cases;
tools.model = @build_model;
tools.resistor = @(name, from, to, value) {name, 'fl_lib/Electrical/Electrical Elements/Resistor', {'R', num(value)}, ...
    {'L1', from, 'R1', to}};
tools.capacitor = @(name, from, to, value, initial_V) {name, 'fl_lib/Electrical/Electrical Elements/Capacitor', ...
    [{'c', num(value), 'r', '0', 'g', '0'}, high_target('vc', initial_V)], {'L1', from, 'R1', to}};
tools.inductor = @(name, from, to, value, initial_A) {name, 'fl_lib/Electrical/Electrical Elements/Inductor', ...
    [{'l', num(value), 'r', '0', 'g', '0'}, high_target('i_L', initial_A)], {'L1', from, 'R1', to}};
tools.current_sensor = @(name, from, to, output) {name, 'fl_lib/Electrical/Electrical Sensors/Current Sensor', {}, ...
    {'L1', from, 'R2', to, 'R1', output}};
tools.voltage_sensor = @(name, node, output) {name, 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor', {}, ...
    {'L1', node, 'R2', 'ground', 'R1', output}};
tools.voltage_between = @(name, from, to, output) {name, 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor', {}, ...
    {'L1', from, 'R2', to, 'R1', output}};
tools.dc_voltage = @(name, node, value) {name, 'fl_lib/Electrical/Electrical Sources/DC Voltage Source', {'v0', num(value)}, ...
    {'L1', node, 'R1', 'ground'}};
tools.sine_signal = @(name, node, amplitude, bias, frequency_Hz, phase_rad) {name, ...
    'fl_lib/Physical Signals/Sources/PS Sine Wave', {'amplitude', num(amplitude), 'bias', num(bias), ...
    'frequency_SI', num(frequency_Hz), 'frequency_SI_unit', 'Hz', 'phase', num(phase_rad), 'phase_unit', 'rad'}, {'R1', node}};
tools.step_signal = @(name, node, time_s, before, after) {name, 'fl_lib/Physical Signals/Sources/PS Step', ...
    {'step_time', num(time_s), 'initial_value', num(before), 'final_value', num(after)}, {'R1', node}};
tools.ramp_signal = @ramp_signal;
tools.constant_signal = @(name, node, value) {name, 'fl_lib/Physical Signals/Sources/PS Constant', {'constant', num(value)}, ...
    {'R1', node}};
tools.voltage_source = @(name, signal, node) {name, 'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source', {}, ...
    {'L1', node, 'R1', signal, 'R2', 'ground'}};
tools.current_source = @(name, signal, node) {name, 'fl_lib/Electrical/Electrical Sources/Controlled Current Source', {}, ...
    {'L1', node, 'R1', signal, 'R2', 'ground'}};
tools.high_target = @high_target;
tools.default_value = @default_value;
tools.num = @num;
end

% 신호 = 처음 값 + 기울기 · t (t = 0에서 시작).
function block = ramp_signal(name, node, initial, slope)
block = {name, 'simulink/Sources/Ramp', {'slope', num(slope), 'start', '0', 'InitialOutput', num(initial)}, {'signal', node}};
end

function text = num(value)
if ischar(value)
    text = value;
else
    text = mat2str(value, 17);
end
end

% 변수의 처음 목표값을 우선순위 High로 둔다 (단위는 블록 기본 단위).
function parameters = high_target(variable, value)
parameters = {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num(value)};
end

% 블록 기본값을 식에 쓴다 (값을 스크립트에 옮겨 적지 않는다).
function value = default_value(library, parameter)
library = strrep(library, '~', newline);
load_system(strtok(library, '/'));
value = ['(' get_param(library, parameter) ')'];
end

function run_cases(prefix, names, build, folder, selected, factor)
if ~isempty(selected)
    names = cellstr(selected);
end
if isempty(folder)
    folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if isempty(factor)
    factor = 1;
end
maxNumCompThreads(1);
time_limit_s = 120;
for k = 1:numel(names)
    model = build_model(prefix, names{k}, build, factor);
    cleanup = onCleanup(@() close_system(model, 0));
    out = sim(model, 'TimeOut', time_limit_s);
    if numel(out.tout) ~= numel(eval(get_param(model, 'OutputTimes')))
        error('%s: 제한 시간 %d s 안에 끝나지 않았다 (%d점).', names{k}, time_limit_s, numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(folder, [prefix names{k} '.csv']), 'w');
    fprintf(file_id, 't_s%s\n', sprintf(',y%d', 1:size(out.yout, 2)));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    fprintf('%s: %d점. t = 0 행:%s\n', names{k}, size(data, 1), sprintf(' %.6g', data(1, 2:end)));
    if factor == 1
        report_speed(model, [prefix names{k}], out.yout, time_limit_s);
    end
    clear cleanup
end
end

function report_speed(model, key, record, time_limit_s)
seconds = NaN;
difference = NaN;
try
    set_param(model, 'MaxStep', 'auto', 'FastRestart', 'on');
    sim(model, 'TimeOut', time_limit_s);
    timer = tic;
    out = sim(model, 'TimeOut', time_limit_s);
    seconds = toc(timer);
    if isequal(size(out.yout), size(record))
        scale = max(max(abs(record), [], 1), 1e-12);
        difference = max(max(abs(out.yout - record), [], 1) ./ scale);
    else
        seconds = NaN;
    end
    set_param(model, 'FastRestart', 'off');
catch
    try
        set_param(model, 'FastRestart', 'off');
    catch
    end
end
fprintf('SPEED,%s,%.6g,%.3e\n', key, seconds, difference);
if ~isempty(getenv('NURI_SPEED_LOG'))
    file_id = fopen(getenv('NURI_SPEED_LOG'), 'a');
    fprintf(file_id, '%s,%.6g,%.3e\n', key, seconds, difference);
    fclose(file_id);
end
end

function model = build_model(prefix, name, build, factor)
libraries = {'fl_lib', 'ee_lib', 'nesl_utility'};
for k = 1:numel(libraries)
    load_system(libraries{k});
end
case_data = build(name);
model = matlab.lang.makeValidName(['m_' prefix name]);
model = model(1:min(end, 60));
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
connect_blocks(model, case_data.blocks);
stop_s = case_data.stop_s;
set_param(model, 'StopTime', num2str(stop_s, 17), 'Solver', 'ode15s', 'RelTol', num2str(1e-10 * factor, 17), ...
    'AbsTol', num2str(1e-12 * factor, 17), 'MaxStep', num2str(stop_s / 4000, 17), 'OutputOption', 'SpecifiedOutputTimes', ...
    'OutputTimes', sprintf('linspace(0, %.17g, %d)', stop_s, case_data.steps + 1), 'SaveOutput', 'on', ...
    'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', 'TimeSaveName', 'tout', ...
    'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
if isfield(case_data, 'options') && ~isempty(case_data.options)
    set_param(model, case_data.options{:});
end
if isfield(case_data, 'prepare')
    case_data.prepare(model);
end
end

function connect_blocks(model, blocks)
add_block('nesl_utility/Solver Configuration', [model '/Solver'], 'UseLocalSolver', 'off');
nodes = containers.Map();
output_count = 0;
for b = 1:numel(blocks)
    spec = blocks{b};
    path = [model '/' spec{1}];
    library = strrep(spec{2}, '~', newline);
    load_system(strtok(library, '/'));
    column = mod(b - 1, 12);
    row = floor((b - 1) / 12);
    add_block(library, path, 'Position', [100 + 260 * column, 100 + 360 * row, 200 + 260 * column, 300 + 360 * row]);
    for p = 1:2:numel(spec{3})
        set_param(path, spec{3}{p}, spec{3}{p + 1});
    end
    handles = get_param(path, 'PortHandles');
    ports = spec{4};
    for p = 1:2:numel(ports)
        node = ports{p + 1};
        if strcmp(ports{p}, 'signal')
            % Simulink 신호를 물리 신호로 바꾼다.
            handle = to_physical(model, handles.Outport(1), spec{1});
        else
            index = str2double(ports{p}(2:end));
            if ports{p}(1) == 'L'
                handle = handles.LConn(index);
            else
                handle = handles.RConn(index);
            end
        end
        if ~isempty(regexp(node, '^y\d+(@.*)?$', 'once'))
            add_output(model, handle, node);
            output_count = output_count + 1;
        elseif isKey(nodes, node)
            add_line(model, nodes(node), handle);
        else
            nodes(node) = handle;
        end
    end
end
% 출력 번호는 모든 출력을 만든 뒤에 정한다.
for k = 1:output_count
    set_param(sprintf('%s/y%d', model, k), 'Port', num2str(k));
end
if isKey(nodes, 'ground')
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', [model '/Ground']);
    ground = get_param([model '/Ground'], 'PortHandles');
    add_line(model, ground.LConn(1), nodes('ground'));
    reference = 'ground';
elseif isKey(nodes, 'tground')
    reference = 'tground';
elseif isKey(nodes, 'rground')
    reference = 'rground';
elseif isKey(nodes, 'tank')
    reference = 'tank';
else
    reference = 'mground';
end
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), nodes(reference));
end

function handle = to_physical(model, signal, name)
converter = [model '/' name '_sps'];
add_block('nesl_utility/Simulink-PS Converter', converter);
ports = get_param(converter, 'PortHandles');
add_line(model, signal, ports.Inport(1));
handle = ports.RConn(1);
end

% 물리 신호 출력 하나. node는 'y3' 또는 'y3@단위'다.
function add_output(model, handle, node)
parts = strsplit(node, '@');
converter = [model '/' parts{1} '_ps'];
add_block('nesl_utility/PS-Simulink Converter', converter);
if numel(parts) > 1
    set_param(converter, 'Unit', parts{2});
end
converter_ports = get_param(converter, 'PortHandles');
add_line(model, handle, converter_ports.LConn(1));
vector = [model '/' parts{1} '_vector'];
outport = [model '/' parts{1}];
add_block('simulink/Math Operations/Reshape', vector);
add_block('simulink/Sinks/Out1', outport);
vector_ports = get_param(vector, 'PortHandles');
outport_ports = get_param(outport, 'PortHandles');
add_line(model, converter_ports.Outport(1), vector_ports.Inport(1));
add_line(model, vector_ports.Outport(1), outport_ports.Inport(1));
end
