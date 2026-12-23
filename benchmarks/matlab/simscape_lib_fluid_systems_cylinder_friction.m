function simscape_lib_fluid_systems_cylinder_friction(output_folder)
% 작업 502e (lib_fluid_systems): Cylinder Friction (IL), (TL) 시험 모델 F1, F2를 Simscape로 풀어 CSV로 쓴다.
% 사용: simscape_lib_fluid_systems_cylinder_friction() -> benchmarks/data/simscape_lib_fluid_systems_cylinder_friction_*.csv
% 모델은 benchmarks/lib_fluid_systems/cylinder_friction_fixtures.jl과 같다.
%   F1: 502 L2 모델 (simscape_lib_fluid_systems_il_actuators의 L2)에 Cylinder Friction (IL)을 더한다.
%   F2: 502b T2 모델 (simscape_lib_fluid_systems_fluid_actuators의 T2)에 Cylinder Friction (TL)을 더한다.
%   마찰 블록의 A, B, C, R은 작동기의 A, B, C, R 포트에 직접 잇는다.
%   매개변수: 정지·쿨롱 비 1.5, 정지 속도 0.01 m/s, 예압 20 N, 쿨롱 계수 1e-4 N/Pa, 점성 100 N·s/m, 환경 압력 대기압.
% 확인된 작동기 포트: 복동 (IL) LConn [C A], RConn [p R B]. 복동 (TL) LConn [HA C A], RConn [p HB R B].
% R2026a 블록에서 확인: 마찰 블록 (IL), (TL) 포트는 LConn [A C], RConn [B R]다. 블록 경로는
%   Actuators/Auxiliary Components이고 매개변수와 단위 이름은 아래와 같다.
% 풀이기 설정과 출력은 두 원래 스크립트와 같다. 출력 F1: v, x, p_A, p_B. F2: v, x, p_A, T_A, p_B, T_B.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
num = @(value) num2str(value, 17);
friction = {'breakaway_Coulomb_ratio', num(1.5), 'breakaway_velocity', num(0.01), 'breakaway_velocity_unit', 'm/s', ...
    'preload_force', num(20), 'preload_force_unit', 'N', 'Coulomb_coeff', num(1e-4), 'Coulomb_coeff_unit', 'N/Pa', ...
    'viscous_coeff', num(100), 'viscous_coeff_unit', 'N*s/m'};
cases = {
    {'F1', @() simscape_lib_fluid_systems_il_actuators([], 'L2'), 'Double-Acting Actuator (IL)', ...
        'SimscapeFluids_lib/Isothermal Liquid/Actuators/Auxiliary Components/Cylinder Friction (IL)', ...
        {'L2', 'R3', 'L1', 'R2'}}
    {'F2', @() simscape_lib_fluid_systems_fluid_actuators([], 'T2'), 'Double-Acting Actuator (TL)', ...
        'SimscapeFluids_lib/Thermal Liquid/Actuators/Auxiliary Components/Cylinder Friction (TL)', ...
        {'L3', 'R4', 'L2', 'R3'}}
    };
% 마찰 블록 포트 선택 (A, B, C, R 순).
friction_ports = {'L1', 'R1', 'L2', 'R2'};
for n = 1:numel(cases)
    item = cases{n};
    model = item{2}();
    actuators = find_actuator(model, item{3});
    actuator_ports = get_param(actuators{1}, 'PortHandles');
    friction_path = [model '/friction'];
    add_block(item{4}, friction_path);
    set_parameters(friction_path, friction);
    ports = get_param(friction_path, 'PortHandles');
    for k = 1:4
        add_line(model, select_port(friction_path, ports, friction_ports{k}), ...
            select_port(actuators{1}, actuator_ports, item{5}{k}), 'autorouting', 'on');
    end
    out = sim(model, 'TimeOut', 600);
    if numel(out.tout) ~= 101
        error('기록이 %d줄이다. 101줄이어야 한다 (제한 시간 초과).', numel(out.tout));
    end
    data = [out.tout(:), out.yout];
    header = cell(1, size(data, 2));
    header{1} = 't_s';
    for k = 2:size(data, 2)
        header{k} = sprintf('y%d', k - 1);
    end
    file_id = fopen(fullfile(output_folder, ['simscape_lib_fluid_systems_cylinder_friction_' item{1} '.csv']), 'w');
    fprintf(file_id, '%s\n', strjoin(header, ','));
    fprintf(file_id, [strjoin(repmat({'%.17e'}, 1, size(data, 2)), ',') '\n'], data');
    fclose(file_id);
    close_system(model, 0);
end
end

function blocks = find_actuator(model, name)
% 참조 블록 이름 끝이 name인 블록을 찾는다.
blocks = {};
candidates = find_system(model, 'SearchDepth', 1, 'Type', 'Block');
for k = 1:numel(candidates)
    % 라이브러리 블록 이름에는 줄바꿈이 들어 있다 (예: Double-Acting Actuator<줄바꿈>(IL)).
    reference = strrep(get_param(candidates{k}, 'ReferenceBlock'), newline, ' ');
    if endsWith(reference, ['/' name])
        blocks{end + 1} = candidates{k}; %#ok<AGROW>
    end
end
if isempty(blocks)
    error('%s 블록을 찾지 못했다.', name);
end
end

function handle = select_port(block, ports, selector)
% 'L2'는 LConn(2), 'R3'은 RConn(3)이다.
index = str2double(selector(2:end));
if selector(1) == 'L'
    group = ports.LConn;
else
    group = ports.RConn;
end
if index > numel(group)
    error('%s: 포트 %s가 없다 (LConn %d, RConn %d).', get_param(block, 'ReferenceBlock'), selector, ...
        numel(ports.LConn), numel(ports.RConn));
end
handle = group(index);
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
