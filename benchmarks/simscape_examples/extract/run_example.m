function run_example(example_id, models, work_root, out_root, budget_s)
% 예제 하나를 받아 (setupExample) 지정한 모델마다 넷리스트, 원래 설정 결과 (ship), 엄격한 결과 (ref), 요약 (json)을 쓴다.
%   models: 모델 이름의 cellstr. 비우면 폴더 안의 모든 slx/mdl.
%   budget_s: 모델 하나에 쓰는 최대 시간 [s].
set(0, 'DefaultFigureVisible', 'off');
warning('off', 'all');
folder = fullfile(work_root, strrep(example_id, '/', '_'));
if ~isfolder(folder), mkdir(folder); end
error_text = '';
for attempt = 1:3
    try
        metadata = findExample(example_id);
        folder = char(setupExample(metadata, folder));
        error_text = '';
        break
    catch e
        error_text = e.message;
        pause(5);
    end
end
cd(folder);
addpath(folder);
if isempty(models)
    listing = [dir('*.slx'); dir('*.mdl')];
    models = erase({listing.name}, {'.slx', '.mdl'});
end
script = extractAfter(example_id, '/');
for i = 1:numel(models)
    out = fullfile(out_root, models{i});
    if ~isfolder(out), mkdir(out); end
    info = new_info(example_id, models{i});
    if ~isempty(error_text)
        info.error = ['setup: ' error_text];
    else
        try
            info = run_model(info, models{i}, script, folder, out, budget_s);
        catch e
            % 중간에 저장한 요약이 있으면 그 내용을 살린다.
            saved = fullfile(out, [models{i} '.summary.json']);
            if isfile(saved)
                previous = jsondecode(fileread(saved));
                if strcmp(previous.kind, 'model'), info.netlist_ok = previous.netlist_ok; info.error = previous.error; end
            end
            info.error = [info.error ' | ' getReport(e, 'extended', 'hyperlinks', 'off')];
        end
    end
    write_json(fullfile(out, [models{i} '.summary.json']), info);
    text = regexprep(char(info.error), '\s+', ' ');
    fprintf('DONE %s ship=%d ref=%d tol=%g diff=%.2g %s\n', models{i}, info.ship_ok, info.ref_ok, info.ref_tol, info.max_diff, text(1:min(end, 300)));
    try, bdclose('all'); catch, end
    close all force
    cd(folder);
end
end

function info = new_info(example_id, model)
info = struct('example_id', example_id, 'model', model, 'kind', '', 'solver', '', 'compiled_solver', '', 'solver_type', '', ...
    'start_time', NaN, 'stop_time', '', 'stop_time_s', NaN, 'rel_tol', '', 'abs_tol', '', 'max_step', '', 'fixed_step', '', ...
    'local_solver', '', 'parameter_source', '', 'elapsed_first_s', NaN, 'execution_first_s', NaN, 'elapsed_second_s', NaN, ...
    'execution_second_s', NaN, 'ship_ok', false, 'ship_points', NaN, 'ref_ok', false, 'ref_solver', '', 'ref_tol', NaN, ...
    'ref_elapsed_s', NaN, 'ref_note', '', 'columns', NaN, 'all_columns', NaN, 'column_policy', '', 'end_time_s', NaN, ...
    'max_diff', NaN, 'max_diff_column', '', 'median_diff', NaN, 'netlist_ok', false, 'block_count', NaN, 'block_kinds', '', ...
    'custom_ssc', '', 'error', '');
end

function info = run_model(info, model, script, folder, out, budget_s)
clock0 = tic;
evalin('base', 'clear');
bdclose('all');
load_system(model);
info.kind = get_param(model, 'BlockDiagramType');
if ~strcmp(info.kind, 'model')
    info.error = '라이브러리라 풀지 않음';
    return
end
% 매개변수: 모델의 콜백만으로 안 되면 예제 스크립트를 실행한 뒤 다시 읽는다.
info.parameter_source = '모델 콜백';
[ok, message] = try_update(model);
callbacks = [get_param(model, 'PreLoadFcn') get_param(model, 'PostLoadFcn') get_param(model, 'InitFcn')];
if ok && ~isempty(regexp(callbacks, 'exist\(', 'once')) && ~isempty(regexpi(callbacks, 'live ?script', 'once'))
    % 콜백이 "live script가 정의한 값이 있으면 그것을 쓴다"는 모델은 스크립트의 값으로 푼다.
    ok = false;
    message = '(콜백이 live script의 값을 먼저 씀)';
end
if ~ok
    first = message;
    saved = fullfile(folder, 'base_after_script.mat');
    note = '';
    if ~isfile(saved)
        note = run_script(folder, script);
        evalin('base', sprintf('save(''%s'')', saved));
    end
    cd(folder);
    try, close all force; catch, end
    bdclose('all');
    evalin('base', sprintf('load(''%s'')', saved));
    load_system(model);
    [ok, message] = try_update(model);
    if ok
        info.parameter_source = '예제 스크립트 실행 후';
    else
        info.error = ['update: ' first ' / 스크립트 후: ' message ' / 스크립트: ' note];
    end
end
info.solver = get_param(model, 'Solver');
info.solver_type = get_param(model, 'SolverType');
info.rel_tol = get_param(model, 'RelTol');
info.abs_tol = get_param(model, 'AbsTol');
info.max_step = get_param(model, 'MaxStep');
info.fixed_step = get_param(model, 'FixedStep');
info.stop_time = get_param(model, 'StopTime');
info.start_time = to_number(model, get_param(model, 'StartTime'), 0);
info.stop_time_s = to_number(model, info.stop_time, NaN);
try, info.compiled_solver = get_param(model, 'CompiledSolverName'); catch, end
solver_blocks = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.activeVariants, ...
    'ReferenceBlock', 'nesl_utility/Solver Configuration');
local = {};
local_blocks = {};
for i = 1:numel(solver_blocks)
    if strcmp(get_param(solver_blocks{i}, 'UseLocalSolver'), 'on')
        local_blocks{end + 1} = solver_blocks{i}; %#ok<AGROW>
        local{end + 1} = sprintf('%s: %s, %s s, FixedCost=%s, MaxNonlinIter=%s', strrep(solver_blocks{i}, newline, ' '), ...
            get_param(solver_blocks{i}, 'LocalSolverChoice'), get_param(solver_blocks{i}, 'LocalSolverSampleTime'), ...
            get_param(solver_blocks{i}, 'DoFixedCost'), get_param(solver_blocks{i}, 'MaxNonlinIter')); %#ok<AGROW>
    end
end
info.local_solver = strjoin(local, '; ');

% 예제가 자체로 가진 .ssc 파일을 복사한다.
ssc = dir(fullfile(folder, '**', '*.ssc'));
names = {};
for i = 1:numel(ssc)
    source = fullfile(ssc(i).folder, ssc(i).name);
    relative = extractAfter(source, [folder filesep]);
    target = fullfile(out, 'ssc', relative);
    if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
    copyfile(source, target, 'f');
    names{end + 1} = relative; %#ok<AGROW>
end
info.custom_ssc = strjoin(names, '; ');
% 설치 폴더의 예제 전용 라이브러리에서 온 부품은 그 패키지 폴더를 통째로 복사한다.
library_root = fullfile(matlabroot, 'toolbox', 'physmod', 'simscape', 'supporting_files', 'example_libraries');
components = find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.allVariants, 'BlockType', 'SimscapeBlock');
for i = 1:numel(components)
    try
        package = ['+' extractBefore([get_param(components{i}, 'SourceFile') '.'], '.')];
        target = fullfile(out, 'ssc', package);
        if isfolder(fullfile(library_root, package)) && ~isfolder(target)
            if ~isfolder(fileparts(target)), mkdir(fileparts(target)); end
            copyfile(fullfile(library_root, package), target);
            info.custom_ssc = strjoin([strsplit(info.custom_ssc, '; '), {package}], '; ');
        end
    catch
    end
end

% 넷리스트가 실패해도 시뮬레이션 결과만 뽑을 수 있도록 기본값을 둔다.
leaf_names = containers.Map('KeyType', 'char', 'ValueType', 'char');
try
    [kinds, count, warnings, leaf_names] = netlist_example(model, out);
    info.netlist_ok = true;
    info.block_kinds = kinds;
    info.block_count = count;
    if ~isempty(warnings), info.error = [info.error ' | 넷리스트 주의: ' warnings]; end
catch e
    info.error = [info.error ' | netlist: ' getReport(e, 'extended', 'hyperlinks', 'off')];
end
write_json(fullfile(out, [model '.summary.json']), info);
if ~ok, return, end

% 끝 시각이 inf이면 10 s로 자른다.
stop_override = {};
if ~isfinite(info.stop_time_s)
    stop_override = {'StopTime', '10'};
    info.stop_time_s = 10;
    info.error = [info.error ' | StopTime inf를 10 s로 자름'];
end
original_log = get_param(model, 'SimscapeLogType');
signals = mark_scope_signals(model, leaf_names);
log_name = get_param(model, 'SimscapeLogName');
common = [{'ReturnWorkspaceOutputs', 'on', 'SimulationMode', 'normal', 'SimscapeLogLimitData', 'off', ...
    'SimscapeLogSimulationStatistics', 'off', 'SimscapeLogOpenViewer', 'off', 'SimscapeLogDecimation', 1, ...
    'SignalLoggingName', 'nuri_signals', ...
    'LimitDataPoints', 'off', 'SaveTime', 'on', 'TimeSaveName', 'nuri_time'}, stop_override];

% 1) 원래 설정
[out1, info.elapsed_first_s, message] = simulate(model, [common, {'SimscapeLogType', 'all', 'SignalLogging', 'on'}], {}, min(240, remaining(clock0, budget_s)));
if ~isempty(message)
    info.error = [info.error ' | ship: ' message];
    return
end
info.execution_first_s = execution_time(out1);
time = out1.get('nuri_time');
info.end_time_s = time(end);
info.ship_points = numel(time);
grid = linspace(info.start_time, info.end_time_s, 401)';
[ship, info] = export_result(model, out1, log_name, signals, grid, fullfile(out, [model '.ship.csv']), info, [], leaf_names);
info.ship_ok = true;
clear out1
write_json(fullfile(out, [model '.summary.json']), info);

% 2) 두 번째 실행의 시간 (원래의 기록 설정)
if info.elapsed_first_s < 150
    [out2, info.elapsed_second_s, message] = simulate(model, [common, {'SimscapeLogType', original_log, 'SignalLogging', 'off'}], {}, 200);
    if isempty(message), info.execution_second_s = execution_time(out2); end
    clear out2
end

% 3) 엄격한 설정. 고정 간격이나 로컬 솔버는 끄고 daessc로 푼다.
variable = strcmp(info.solver_type, 'Variable-step');
block_settings = {};
for i = 1:numel(local_blocks)
    block_settings(end + 1, :) = {local_blocks{i}, 'UseLocalSolver', 'off'}; %#ok<AGROW>
end
if ~variable || ~isempty(local_blocks)
    info.ref_note = '고정 간격/로컬 솔버를 끄고 가변 간격으로 풂';
end
plan = {};
levels = [1e-9 1e-8 1e-7 1e-6 1e-5 1e-4];
limit_s = 150;
% 다시 풀 때는 환경 변수로 첫 허용 오차와 시도 하나의 한도를 바꾼다.
if ~isempty(getenv('NURI_FIRST_TOL')), levels = levels(levels >= 0.99 * str2double(getenv('NURI_FIRST_TOL'))); end
if ~isempty(getenv('NURI_LIMIT_S')), limit_s = str2double(getenv('NURI_LIMIT_S')); end
for tolerance = levels
    plan(end + 1, :) = {'daessc', tolerance}; %#ok<AGROW>
    if variable && any(strcmp(info.solver, {'ode15s', 'ode23t', 'ode23s', 'ode23tb'})) && tolerance >= 1e-7
        plan(end + 1, :) = {info.solver, tolerance}; %#ok<AGROW>
    end
end
failures = {};
for i = 1:size(plan, 1)
    left = remaining(clock0, budget_s);
    if left < 15, failures{end + 1} = '시간 한도'; break, end %#ok<AGROW>
    text = num2str(plan{i, 2});
    options = [common, {'SimscapeLogType', 'all', 'SignalLogging', 'on', 'SolverType', 'Variable-step', 'Solver', plan{i, 1}, ...
        'RelTol', text, 'AbsTol', text, 'AutoScaleAbsTol', 'off', 'MinStep', 'auto', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', mat2str(grid', 17)}];
    if ~variable, options = [options, {'MaxStep', 'auto'}]; end %#ok<AGROW>
    [out3, elapsed, message] = simulate(model, options, block_settings, min(limit_s, left));
    if isempty(message)
        time = out3.get('nuri_time');
        if abs(time(end) - info.end_time_s) > 1e-3 * max(abs(info.end_time_s - info.start_time), eps)
            info.ref_note = [info.ref_note sprintf('; 끝 시각 %g (ship %g)', time(end), info.end_time_s)];
        end
        [ref, info] = export_result(model, out3, log_name, signals, grid, fullfile(out, [model '.ref.csv']), info, ship.names, leaf_names);
        info.ref_ok = true;
        info.ref_solver = plan{i, 1};
        info.ref_tol = plan{i, 2};
        info.ref_elapsed_s = elapsed;
        [info.max_diff, info.max_diff_column, info.median_diff] = difference(ship, ref);
        break
    end
    failures{end + 1} = sprintf('%s %s: %s', plan{i, 1}, text, message); %#ok<AGROW>
end
if ~isempty(failures), info.ref_note = [info.ref_note ' 실패한 시도: ' strjoin(failures, ' // ')]; end
end

function left = remaining(clock0, budget_s)
left = max(1, budget_s - toc(clock0));
end

function note = run_script(folder, script)
% 예제 스크립트를 기본 작업 공간에서 실행한다. 중간에 실패해도 그때까지의 변수를 쓴다.
note = '';
try
    evalin('base', sprintf('run(''%s'')', fullfile(folder, [script '.m'])));
catch e
    note = full_message(e);
end
end

function [ok, message] = try_update(model)
ok = true;
message = '';
try
    set_param(model, 'SimulationCommand', 'update');
catch e
    ok = false;
    message = full_message(e);
end
end

function text = full_message(e)
text = e.message;
for i = 1:numel(e.cause)
    text = [text ' <- ' full_message(e.cause{i})]; %#ok<AGROW>
end
text = regexprep(text, '<[^>]*>', '');
text = regexprep(text, '\s+', ' ');
text = text(1:min(end, 900));
end

function value = to_number(model, text, default)
value = str2double(text);
if isnan(value)
    try, value = double(slResolve(text, model)); catch, value = default; end
end
end

function [result, elapsed, message] = simulate(model, options, blocks, limit_s)
input = Simulink.SimulationInput(model);
input = input.setModelParameter(options{:});
% 실시간 속도 맞춤은 끈다.
try
    if strcmp(get_param(model, 'EnablePacing'), 'on'), input = input.setModelParameter('EnablePacing', 'off'); end
catch
end
for i = 1:size(blocks, 1)
    input = input.setBlockParameter(blocks{i, 1}, blocks{i, 2}, blocks{i, 3});
end
input = input.setModelParameter('TimeOut', limit_s, 'CaptureErrors', 'on');
message = '';
started = tic;
try
    result = sim(input);
catch e
    result = [];
    elapsed = toc(started);
    message = full_message(e);
    return
end
elapsed = toc(started);
if ~isempty(result.ErrorMessage)
    message = result.ErrorMessage;
    try
        message = full_message(result.SimulationMetadata.ExecutionInfo.ErrorDiagnostic.Diagnostic);
    catch
    end
    message = regexprep(message, '\s+', ' ');
    message = message(1:min(end, 900));
    return
end
event = result.SimulationMetadata.ExecutionInfo.StopEvent;
if strcmpi(event, 'Timeout')
    time = result.get('nuri_time');
    message = sprintf('시간 초과 (%g s, t = %g까지)', limit_s, time(end));
end
end

function seconds = execution_time(result)
seconds = result.SimulationMetadata.TimingInfo.ExecutionElapsedWallTime;
end

function signals = mark_scope_signals(model, leaf_names)
% Scope, To Workspace, Display, 최상위 Outport로 들어가는 신호에 기록을 켠다. 반환: n x 2 {기록 이름, 열 이름}.
signals = cell(0, 2);
sinks = {};
for type = {'Scope', 'ToWorkspace', 'Display'}
    sinks = [sinks; find_system(model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'MatchFilter', @Simulink.match.activeVariants, 'BlockType', type{1})]; %#ok<AGROW>
end
sinks = [sinks; find_system(model, 'SearchDepth', 1, 'BlockType', 'Outport')];
marked = [];
for i = 1:numel(sinks)
    try
        if strcmp(get_param(sinks{i}, 'Commented'), 'on'), continue, end
        ports = get_param(sinks{i}, 'PortHandles');
        for p = 1:numel(ports.Inport)
            line = get_param(ports.Inport(p), 'Line');
            if line <= 0, continue, end
            source = get_param(line, 'SrcPortHandle');
            if source <= 0 || any(marked == source), continue, end
            name = sprintf('nuri_%d', size(signals, 1) + 1);
            set_param(source, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', name, ...
                'DataLoggingDecimateData', 'off', 'DataLoggingLimitDataPoints', 'off');
            marked(end + 1) = source; %#ok<AGROW>
            label = get_param(line, 'Name');
            if isempty(label)
                label = sprintf('%s:%d', get_param(get_param(source, 'Parent'), 'Name'), get_param(source, 'PortNumber'));
            end
            signals(end + 1, :) = {name, sprintf('%s:%d|%s', strip_model(sinks{i}, model, leaf_names), p, clean(label))}; %#ok<AGROW>
        end
    catch e
        fprintf('SIGNAL? %s: %s\n', clean(sinks{i}), clean(e.message));
    end
end
end

function [result, info] = export_result(model, output, log_name, signals, grid, file, info, wanted, leaf_names)
% Simscape 로그와 Scope 신호를 grid 시각으로 옮겨 csv로 쓴다. wanted가 있으면 그 열만 그 순서로 쓴다.
names = {};
data = {};
keep = [];
try
    simlog = output.get(log_name);
catch
    simlog = [];
end
if ~isempty(simlog)
    states = state_names(model);
    [names, data, keep] = walk_log(simlog, model, grid, states, leaf_names);
end
total = numel(names);
if isempty(wanted)
    info.all_columns = total;
    if total > 200
        names = names(logical(keep));
        data = data(logical(keep));
        info.column_policy = '상태와 센서만';
    else
        info.column_policy = '모든 변수';
    end
end
logged = [];
try, logged = output.get('nuri_signals'); catch, end
if ~isempty(logged)
    for i = 1:size(signals, 1)
        try
            element = logged.getElement(signals{i, 1});
            if isempty(element), continue, end
            if isa(element, 'Simulink.SimulationData.Dataset'), element = element{1}; end
            [n, d] = read_signal(element.Values, signals{i, 2}, grid);
        catch e
            fprintf('SIGNAL? %s: %s\n', signals{i, 2}, clean(e.message));
            continue
        end
        names = [names, n]; %#ok<AGROW>
        data = [data, d]; %#ok<AGROW>
    end
end
% 같은 열 이름에는 번호를 붙인다.
[~, first] = unique(names, 'stable');
for i = reshape(setdiff(1:numel(names), first), 1, [])
    names{i} = sprintf('%s#%d', names{i}, i);
end
matrix = [data{:}];
if ~isempty(wanted)
    [found, position] = ismember(wanted, names);
    full_matrix = nan(numel(grid), numel(wanted));
    full_matrix(:, found) = matrix(:, position(found));
    matrix = full_matrix;
    names = wanted;
end
info.columns = numel(names);
result.names = names;
result.matrix = matrix;
fid = fopen(file, 'w', 'n', 'UTF-8');
fprintf(fid, 't|s');
fprintf(fid, ',"%s"', names{:});
fprintf(fid, '\n');
format = ['%.12g' repmat(',%.12g', 1, numel(names)) '\n'];
fprintf(fid, format, [grid, matrix]');
fclose(fid);
end

function states = state_names(model)
states = {};
try
    initial = Simulink.BlockDiagram.getInitialState(model);
    if isa(initial, 'Simulink.SimulationData.Dataset')
        for i = 1:initial.numElements
            element = initial.getElement(i);
            for name = {'Name', 'StateName'}
                try, states{end + 1} = char(element.(name{1})); catch, end %#ok<AGROW>
            end
        end
        return
    end
    for i = 1:numel(initial.signals)
        if ~isempty(initial.signals(i).stateName), states{end + 1} = initial.signals(i).stateName; end %#ok<AGROW>
    end
catch e
    fprintf('STATES? %s\n', clean(e.message));
end
end

function [names, data, keep] = walk_log(root, model, grid, states, leaf_names)
names = {};
data = {};
keep = [];
paths = containers.Map('KeyType', 'char', 'ValueType', 'any');
unit_cache = containers.Map('KeyType', 'char', 'ValueType', 'char');
last_time = [];
last_index = [];
visit(root, '', '', '', model, false);
    function visit(node, block_id, block_path, member, id_path, is_sensor)
        if node.hasTag('blockPath')
            tag = node.getTag('blockPath');
            sid = char(tag{2});
            if ~strcmp(sid, block_id)
                if ~isKey(paths, sid)
                    entry = {id_path, ''};
                    try
                        full = getfullname(sid);
                        entry{1} = strip_model(full, model, leaf_names);
                        entry{2} = get_param(full, 'ReferenceBlock');
                    catch
                    end
                    paths(sid) = entry;
                end
                entry = paths(sid);
                block_id = sid;
                block_path = [entry{1} char(regexp(id_path, '\(\d+\)$', 'match', 'once'))];
                is_sensor = contains(entry{2}, 'Sensor');
                member = '';
            end
        end
        series = node.series;
        if series.points > 0
            unit = si_unit(series.unit, unit_cache);
            values = reshape(double(series.values(unit)), series.points, []);
            time = series.time;
            if ~isequal(time, last_time)
                last_time = time;
                last_index = locate(time, grid);
            end
            sampled = sample(time, values, grid, last_index, false);
            for c = 1:size(values, 2)
                text = member;
                if size(values, 2) > 1, text = sprintf('%s(%d)', member, c); end
                names{end + 1} = sprintf('%s|%s|%s', block_path, text, unit); %#ok<AGROW>
                data{end + 1} = sampled(:, c); %#ok<AGROW>
                keep(end + 1) = is_sensor || any(strcmp(id_path, states)); %#ok<AGROW>
            end
        end
        children = node.childIds;
        for k = 1:numel(children)
            if strcmp(children{k}, 'SimulationStatistics'), continue, end
            if isempty(member), inner = children{k}; else, inner = [member '.' children{k}]; end
            kids = node.child(children{k});
            for q = 1:numel(kids)
                % 부품 배열은 노드가 배열이다. 원소 번호를 이름에 붙인다.
                index_text = '';
                if numel(kids) > 1, index_text = sprintf('(%d)', q); end
                visit(kids(q), block_id, block_path, [inner index_text], [id_path '.' children{k} index_text], is_sensor);
            end
        end
    end
end

function index = locate(time, grid)
% 각 grid 시각 이하의 마지막 표본 번호 (사건 시각의 겹친 표본에서는 뒤쪽).
index = ones(numel(grid), 1);
k = 1;
for i = 1:numel(grid)
    limit = grid(i) + 1e-12 * max(1e-6, abs(grid(i)));
    while k < numel(time) && time(k + 1) <= limit
        k = k + 1;
    end
    index(i) = k;
end
end

function sampled = sample(time, values, grid, index, hold_value)
sampled = values(index, :);
if hold_value, return, end
next = min(index + 1, numel(time));
time = time(:);
width = time(next) - time(index);
fraction = zeros(numel(grid), 1);
inside = width > 0;
fraction(inside) = (grid(inside) - time(index(inside))) ./ width(inside);
fraction = min(max(fraction, 0), 1);
sampled = sampled + fraction .* (values(next, :) - sampled);
end

function [names, data] = read_signal(values, label, grid)
names = {};
data = {};
if isstruct(values)
    fields = fieldnames(values);
    for i = 1:numel(fields)
        [n, d] = read_signal(values.(fields{i}), [label '.' fields{i}], grid);
        names = [names, n]; %#ok<AGROW>
        data = [data, d]; %#ok<AGROW>
    end
    return
end
time = values.Time;
if isempty(time), return, end
raw = double(values.Data);
if values.IsTimeFirst || (ismatrix(raw) && size(raw, 1) == numel(time))
    raw = reshape(raw, numel(time), []);
else
    raw = reshape(raw, [], numel(time))';
end
hold_value = false;
try, hold_value = contains(lower(char(values.DataInfo.Interpolation.Name)), 'zoh'); catch, end
sampled = sample(time, raw, grid, locate(time, grid), hold_value);
for c = 1:size(sampled, 2)
    text = label;
    if size(sampled, 2) > 1, text = sprintf('%s(%d)', label, c); end
    names{end + 1} = [text '|signal']; %#ok<AGROW>
    data{end + 1} = sampled(:, c); %#ok<AGROW>
end
end

function unit = si_unit(source, cache)
% Simscape 단위를 같은 차원의 SI 단위로 바꾼다. 알 수 없으면 원래 단위를 쓴다.
source = char(source);
if isKey(cache, source)
    unit = cache(source);
    return
end
angular = {'rad', 'rad/s', 'rad/s^2', 'rad/s^3', 'N*m/rad', 'N*m*s/rad', 'N/(rad/s)', 'V/(rad/s)', 'm^3/rad', 'm/rad', 'kg/rad'};
general = {'1', 'm', 'kg', 's', 'K', 'A', 'm/s', 'm/s^2', 'N', 'N*m', 'W', 'Pa', 'V', 'Ohm', 'S', 'F', 'H', 'C', 'Wb', 'T', 'A/m', ...
    'kg/s', 'm^3', 'm^2', 'm^3/s', 'kg/m^3', 'm^3/kg', 'J/kg', 'J/(kg*K)', 'J/K', 'W/K', 'W/(m*K)', 'W/(m^2*K)', 'W/m^2', 'K/W', ...
    'Pa*s', 'm^2/s', 'N/m', 'N*s/m', 'N*s^2/m', '1/s', '1/s^2', '1/K', '1/Pa', '1/m', 'kg*m^2', 'kg*m', 'kg/s^2', 'V/m', ...
    'mol', 'mol/s', 'mol/m^3', 'J/mol', 'kg/mol', 'mol/(m^2*s)', 'A/m^2', 'A/m^3', 'V/K', 'J/m^3', 'J/(m^3*K)', 'K/s', 'Pa/s', ...
    'kg/(m^2*s)', 'kg/(s*Pa)', 'm^3/(s*Pa)', 'kg*m/s', 'N/s', 'W/s', 'A/s', 'V/s', 'H/m', 'F/m', 'Ohm*m', 'Ohm*m^2', '1/Wb', '1/H', 'A/V^2', ...
    'V^2', 'A^2', 'm^4', 'm*s', 'Pa*s/m^3', 'Pa*s^2/m^6', 'kg/m', 'J*s', 'kg/(m^3*s)', 'kg/(m^3*K)', 'kg/(m^3*Pa)', 'J/(kg*Pa)'};
if any(strcmp(source, [general, angular]))
    unit = source;
elseif ~isempty(regexp(source, 'rad|rev|rpm|deg(?![CFKR])', 'once')) && ~isempty(pick(source, angular))
    unit = pick(source, angular);
elseif ~isempty(regexp(source, 'J|Wh|cal|Btu|hr|W\*', 'once')) && pm_commensurate(source, 'J')
    unit = 'J';
elseif ~isempty(pick(source, general))
    unit = pick(source, general);
else
    unit = source;
    fprintf('UNIT? %s\n', source);
end
cache(source) = unit; %#ok<NASGU>
end

function unit = pick(source, candidates)
unit = '';
for i = 1:numel(candidates)
    if pm_commensurate(source, candidates{i})
        unit = candidates{i};
        return
    end
end
end

function [worst, column, middle] = difference(ship, ref)
% 열마다 max|ship - ref| / ref의 변화 폭. 변화가 거의 없는 열은 크기의 1e-6을 폭으로 쓴다.
range = max(ref.matrix, [], 1) - min(ref.matrix, [], 1);
scale = max(range, 1e-6 * max(abs(ref.matrix), [], 1));
gap = max(abs(ship.matrix - ref.matrix), [], 1);
relative = gap ./ scale;
relative(gap == 0) = 0;
valid = isfinite(relative);
worst = NaN;
column = '';
middle = NaN;
if any(valid)
    middle = median(relative(valid));
    relative(~valid) = -1;
    [worst, k] = max(relative);
    column = ref.names{k};
end
end

function text = strip_model(path, model, leaf_names)
% 정리된 경로에서는 어느 블록이었는지 알 수 없으므로 원래 전체 경로로 먼저 찾는다.
if isKey(leaf_names, path)
    path = leaf_names(path);
end
text = clean(path);
if startsWith(text, [model '/']), text = extractAfter(text, [model '/']); end
end

function text = clean(text)
text = strrep(strrep(regexprep(char(text), '\s+', ' '), '"', ''''), '|', '/');
end

function write_json(file, info)
fid = fopen(file, 'w', 'n', 'UTF-8');
fprintf(fid, '%s', jsonencode(info, 'PrettyPrint', true));
fclose(fid);
end
