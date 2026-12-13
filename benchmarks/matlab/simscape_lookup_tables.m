function model = simscape_lookup_tables(output_folder, name)
% 작업 056a: PS Lookup Table (1D~4D)의 시험 모델 T1~T6을 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lookup_tables()                 -> benchmarks/data/simscape_lookup_table_T1.csv ... T6.csv
%       simscape_lookup_tables(output_folder)    -> 그 폴더에 같은 이름으로
%       model = simscape_lookup_tables([], name) -> 모델 name (예: 'T1')만 만들고 이름을 돌려준다
% 모델은 docs/tasks/056a-lookup-tables.md의 표, prototypes/056a-lookup/lookup_prototype.jl과 같다.
% 입력 u_d = PS Sine Wave (A, bias b, f [Hz], 위상 φ [rad]) -> PS Lookup Table -> 출력 y1.
% y2 = PS Integrator (x0 = 0)(y1).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep = 1/50 s. 기록 시각 101개 (0..1 s 등간격).
% 포트 (R2026a): 표 LConn(d) = 입력 d, RConn(1) = 출력. PS Sine Wave와 PS Integrator RConn(1) = 출력.

names = {'T1', 'T2', 'T3', 'T4', 'T5', 'T6'};
if nargin >= 2
    model = build_model(name);
    return
end
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
for k = 1:numel(names)
    model = build_model(names{k});
    set_param(model, 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-13', 'MaxStep', '0.02');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_lookup_table_' names{k} '.csv']), 'w');
    fprintf(file_id, 't_s,y1,y2\n');
    fprintf(file_id, '%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function spec = model_spec(name)
% 표 값의 식은 Julia 시제품의 table3, table4와 같다 (첨자는 1부터).
table3 = @(i, j, k) sin(i + 2 * j) + 0.3 * k - 0.1 * i .* k;
table4 = @(i, j, k, l) cos(i + j) + 0.2 * k .* l - 0.1 * i .* l + 0.05 * j;
switch name
    case 'T1'
        spec = struct('grids', {{[0 1 2.5 3 5]}}, 'values', [0 2 1 1.5 0.5], 'interp', 'linear', 'extrap', 'linear', ...
            'inputs', [3.0 2.4 1.5 0.0]);
    case 'T2'
        spec = struct('grids', {{[0 1 2.5 3 5]}}, 'values', [0 2 1 1.5 0.5], 'interp', 'smooth', 'extrap', 'linear', ...
            'inputs', [3.0 2.4 1.5 0.0]);
    case 'T3'
        spec = struct('grids', {{[5 4 2.5 2 1]}}, 'values', [4 1.5 1 3 0], 'interp', 'smooth', 'extrap', 'nearest', ...
            'inputs', [3.5 3.1 1.0 0.0]);
    case 'T4'
        values = [0 1 0 2; 1 3 2 0; 2 0 1 1; 0 1 3 2; 1 2 0 4];
        spec = struct('grids', {{[0 1 2.5 3 5], [0 0.5 2 4]}}, 'values', values, 'interp', 'linear', 'extrap', 'linear', ...
            'inputs', [3.0 2.4 1.0 0.0; 2.5 2.1 1.7 0.3]);
    case 'T5'
        [i, j, k] = ndgrid(1:4, 1:4, 1:3);
        spec = struct('grids', {{[0 1 2.5 4], [3 2 0.5 0], [0 0.7 1.5]}}, 'values', table3(i, j, k), ...
            'interp', 'linear', 'extrap', 'nearest', 'inputs', [2.6 2.1 1.1 0.0; 2.0 1.4 1.75 0.4; 1.2 0.8 0.8 0.2]);
    otherwise
        [i, j, k, l] = ndgrid(1:3, 1:3, 1:3, 1:3);
        spec = struct('grids', {{[0 1 2], [0 0.5 1.5], [2 1 0], [0 1 3]}}, 'values', table4(i, j, k, l), ...
            'interp', 'linear', 'extrap', 'linear', ...
            'inputs', [1.3 1.1 1.1 0.0; 1.0 0.8 1.75 0.4; 1.2 0.9 0.8 0.2; 1.8 1.4 0.6 0.1]);
end
end

function model = build_model(name)
model = ['lookup_table_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
spec = model_spec(name);
D = numel(spec.grids);
table = [model '/table'];
args = {};
if D == 1
    args = {'x', mat2str(spec.grids{1}, 17)};
else
    for d = 1:D
        args = [args, {sprintf('x%d', d), mat2str(spec.grids{d}, 17)}]; %#ok<AGROW>
    end
end
if D <= 2
    values = mat2str(spec.values, 17);
else
    values = sprintf('reshape(%s, %s)', mat2str(spec.values(:)', 17), mat2str(size(spec.values)));
end
add_block(sprintf('fl_lib/Physical Signals/Lookup Tables/PS Lookup Table (%dD)', D), table, args{:}, 'f', values, ...
    'interp_method', ['simscape.enum.interpolation.' spec.interp], 'extrap_method', ['simscape.enum.extrapolation.' spec.extrap]);
table_ports = get_param(table, 'PortHandles');
for d = 1:D
    source = sprintf('%s/u%d', model, d);
    add_block('fl_lib/Physical Signals/Sources/PS Sine Wave', source, ...
        'amplitude', num2str(spec.inputs(d, 1), 17), 'bias', num2str(spec.inputs(d, 2), 17), ...
        'frequency_SI', num2str(spec.inputs(d, 3), 17), 'frequency_SI_unit', 'Hz', 'phase', num2str(spec.inputs(d, 4), 17));
    source_ports = get_param(source, 'PortHandles');
    add_line(model, source_ports.RConn(1), table_ports.LConn(d), 'autorouting', 'on');
end
integral = [model '/integral'];
add_block('fl_lib/Physical Signals/Linear Operators/PS Integrator', integral, 'x0', '0');
integral_ports = get_param(integral, 'PortHandles');
add_line(model, table_ports.RConn(1), integral_ports.LConn(1), 'autorouting', 'on');
add_output(model, table_ports.RConn(1), 1);
add_output(model, integral_ports.RConn(1), 2);
add_block('nesl_utility/Solver Configuration', [model '/Solver']);
solver = get_param([model '/Solver'], 'PortHandles');
add_line(model, solver.RConn(1), table_ports.RConn(1), 'autorouting', 'on');
set_param(model, 'StopTime', '1', 'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 1, 101)', ...
    'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', 'SaveTime', 'on', ...
    'TimeSaveName', 'tout', 'LimitDataPoints', 'off', 'ReturnWorkspaceOutputs', 'on', 'SimscapeLogType', 'none');
end

function add_output(model, handle, index)
converter = sprintf('%s/y%d_ps', model, index);
outport = sprintf('%s/y%d', model, index);
add_block('nesl_utility/PS-Simulink Converter', converter);
add_block('simulink/Sinks/Out1', outport, 'Port', num2str(index));
c = get_param(converter, 'PortHandles');
o = get_param(outport, 'PortHandles');
add_line(model, handle, c.LConn(1), 'autorouting', 'on');
add_line(model, c.Outport(1), o.Inport(1), 'autorouting', 'on');
end
