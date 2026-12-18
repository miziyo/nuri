function simscape_lib_fluid_systems_tl_pipe_probe(output_folder)
% 작업 501i (lib_fluid_systems): Simscape Fluids Pipe (TL)의 분할 방식을 확인한다.
% 작업 059b의 시험 모델 P1 (simscape_thermal_liquid_pipe.m)에서 관 1 (Foundation Pipe (TL))만
% Fluids Pipe (TL) (사용자 지정 단면 S 1e-4 m², D_h 0.0113 m, 같은 길이·거칠기·추가 길이·시작값)로 바꾼다.
% 분할 수 1과 3으로 푼다. Nuri는 분할마다 Foundation 관 하나를 이어 붙인 회로와 비교한다.
% 출력: benchmarks/data/simscape_lib_fluid_systems_tl_pipe_probe_N1.csv, _N3.csv (열은 P1과 같다: mdot, phi, p1, T1, p2, T2).
% 대화 상자 매개변수 이름 목록은 local/ssc/lib_fluid_systems_pipe_tl_dialog.txt에 쓴다 (커밋하지 않는다).
if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
num = @(value) num2str(value, 17);
spec = thermal_liquid_pipe_models('P1');
segments = [1 3];
for n = 1:numel(segments)
    model = simscape_thermal_liquid_pipe([], 'P1');
    old = [model '/b3'];
    % 관 1의 선을 지운다. 절점 n0은 b1-b2 선이 남는다. h1, n1은 다시 잇는다.
    lines = get_param(old, 'LineHandles');
    all_lines = [lines.LConn lines.RConn];
    for k = 1:numel(all_lines)
        if all_lines(k) > 0
            delete_line(all_lines(k));
        end
    end
    delete_block(old);
    load_system('SimscapeFluids_lib');
    pipe = [model '/fluids_pipe'];
    add_block('SimscapeFluids_lib/Thermal Liquid/Pipes & Fittings/Pipe (TL)', pipe);
    if n == 1
        dialog_folder = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'local', 'ssc');
        if ~exist(dialog_folder, 'dir')
            mkdir(dialog_folder);
        end
        names = fieldnames(get_param(pipe, 'DialogParameters'));
        file_id = fopen(fullfile(dialog_folder, 'lib_fluid_systems_pipe_tl_dialog.txt'), 'w');
        for k = 1:numel(names)
            fprintf(file_id, '%s = %s\n', names{k}, get_param(pipe, names{k}));
        end
        fclose(file_id);
    end
    p = spec.p;
    % 열거 값은 전체 이름으로 준다 (fluids.thermal_liquid.pipes_fittings.enum.*).
    % 시작값 이름은 p0_vec, T0_vec다 (Foundation 관의 p0, T0이 아니다). 열전달은 기본값 (Gnielinski)이다.
    enum_prefix = 'fluids.thermal_liquid.pipes_fittings.enum.';
    params = {'num_segments', num2str(segments(n)), 'pipe_length', num(p.L1), 'pipe_length_unit', 'm', ...
        'cross_section_geometry', [enum_prefix 'CrossSectionGeometry.Custom'], ...
        'area', num(p.S1), 'area_unit', 'm^2', 'Dh', num(p.D1), 'Dh_unit', 'm', ...
        'pressure_loss_spec', [enum_prefix 'PressureLossSpec.Haaland'], ...
        'local_pressure_loss_spec', [enum_prefix 'LocalLossSpec.AggregateLength'], ...
        'length_add', num(p.La1), 'length_add_unit', 'm', ...
        'roughness_spec', [enum_prefix 'RoughnessSpec.Custom'], 'roughness', num(p.e1), 'roughness_unit', 'm', ...
        'dynamic_compressibility', 'true', 'inertia', 'false', ...
        'p0_vec', num(p.p10), 'p0_vec_unit', 'Pa', 'T0_vec', num(p.T10), 'T0_vec_unit', 'K'};
    set_parameters(pipe, params);
    ports = get_param(pipe, 'PortHandles');
    handles = [ports.LConn ports.RConn];
    port_a = ports.LConn(1);
    port_b = ports.RConn(1);
    rest = setdiff(handles, [port_a port_b], 'stable');
    if numel(rest) ~= 1
        error('Pipe (TL): 포트가 %d개다 (LConn %d, RConn %d). A, B, H 세 개를 예상했다.', numel(handles), ...
            numel(ports.LConn), numel(ports.RConn));
    end
    port_h = rest(1);
    settings = get_param([model '/b1'], 'PortHandles');
    mass = get_param([model '/b4'], 'PortHandles');
    pipe2 = get_param([model '/b5'], 'PortHandles');
    sensor1 = get_param([model '/b8'], 'PortHandles');
    add_line(model, settings.RConn(1), port_a, 'autorouting', 'on');
    add_line(model, port_h, mass.LConn(1), 'autorouting', 'on');
    add_line(model, port_b, pipe2.LConn(1), 'autorouting', 'on');
    % 관 1의 선을 지워도 b5와 b8 사이의 가지 선은 남는다. 그때는 b8을 다시 잇지 않는다.
    if get_param(sensor1.LConn(1), 'Line') == -1
        add_line(model, port_b, sensor1.LConn(1), 'autorouting', 'on');
    end
    out = sim(model, 'TimeOut', 300);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, sprintf('simscape_lib_fluid_systems_tl_pipe_probe_N%d.csv', segments(n))), 'w');
    fprintf(file_id, '%s\n', strjoin([{'t_s'}, spec.output_names], ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function set_parameters(block, params)
% 매개변수를 하나씩 준다. 실패하면 블록의 대화 상자 매개변수 이름을 오류 문구에 넣는다.
for k = 1:2:numel(params)
    try
        set_param(block, params{k}, params{k + 1});
    catch failure
        names = fieldnames(get_param(block, 'DialogParameters'));
        error('%s: %s = %s 실패 (%s). 매개변수 이름: %s', get_param(block, 'ReferenceBlock'), params{k}, ...
            params{k + 1}, failure.message, strjoin(names', ', '));
    end
end
end
