function model = simscape_scattered_lookup_tables(output_folder, name)
% 작업 056b: PS Scattered Lookup Table (2D), (3D)의 시험 모델 S1~S5를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_scattered_lookup_tables()              -> benchmarks/data/simscape_scattered_lookup_S1.csv ... S5.csv
%       simscape_scattered_lookup_tables(output_folder) -> 그 폴더에 같은 이름으로
%       model = simscape_scattered_lookup_tables([], name) -> 모델 name (예: 'S1')만 만들고 이름을 돌려준다
% 모델 정의는 scattered_lookup_models.m에 있다.
% 입력 u_d = PS Sine Wave (A, bias b, f [Hz], 위상 φ [rad]) -> PS Scattered Lookup Table -> 출력 y1.
% y2 = PS Integrator (x0 = 0)(y1).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep = 1/50 s. 기록 시각 101개 (0..1 s 등간격).
% 포트 (R2026a): 표 LConn(d) = 입력 d, RConn(1) = 출력. 매개변수 x1, x2 (, x3) = 점 좌표, f = 값.

names = {'S1', 'S2', 'S3', 'S4', 'S5'};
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
    file_id = fopen(fullfile(output_folder, ['simscape_scattered_lookup_' names{k} '.csv']), 'w');
    fprintf(file_id, 't_s,y1,y2\n');
    fprintf(file_id, '%.17e,%.17e,%.17e\n', data');
    fclose(file_id);
    close_system(model, 0);
end
end

function model = build_model(name)
model = ['scattered_lookup_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
spec = scattered_lookup_models(name);
D = size(spec.points, 2);
table = [model '/table'];
args = {};
for d = 1:D
    args = [args, {sprintf('x%d', d), mat2str(spec.points(:, d)', 17)}]; %#ok<AGROW>
end
add_block(sprintf('fl_lib/Physical Signals/Lookup Tables/PS Scattered Lookup Table (%dD)', D), table, args{:}, ...
    'f', mat2str(spec.values(:)', 17), 'extrap_method', ['simscape.enum.extrapolation_slu.' spec.extrap]);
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
