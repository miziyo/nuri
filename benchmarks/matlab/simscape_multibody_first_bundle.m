function simscape_multibody_first_bundle(output_folder)
% 작업 060: Simscape Multibody 첫 묶음 비교 모델 MB4 (3D 이중 진자), MB5 (4절 링크)를 풀어 CSV로 쓴다.
% 사용: simscape_multibody_first_bundle()              -> benchmarks/data/simscape_multibody_<이름>.csv
%       simscape_multibody_first_bundle(output_folder) -> 그 폴더에 같은 이름으로
% Nuri 쪽 같은 기구: packages/NuriMultibody/test/fixtures.jl의 double_pendulum_3d(), four_bar().
% 출력 열: t_s, 관절마다 q [rad], w [rad/s] (MB4: shoulder, elbow / MB5: A, B, D).
% 풀이기: ode15s, RelTol 1e-10, AbsTol 1e-12. 기록 시각 501개 (0~5 s).
%
% 주의: 이 스크립트는 클라우드에서 MATLAB 없이 썼다. 블록 매개변수 이름 (Brick Solid, Rigid Transform,
% Revolute Joint, Mechanism Configuration)은 PC에서 처음 실행할 때 확인한다.
% set_param이 실패하면 show_dialog_parameters(블록 경로)로 실제 이름을 출력하고 이 파일을 고친다.

if nargin < 1 || isempty(output_folder)
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
cases = {'MB4', 'MB5'};
for index = 1:numel(cases)
    name = cases{index};
    [model, header] = build_case(name);
    set_param(model, 'StopTime', '5', 'Solver', 'ode15s', 'RelTol', '1e-10', 'AbsTol', '1e-12', ...
        'OutputOption', 'SpecifiedOutputTimes', 'OutputTimes', 'linspace(0, 5, 501)', ...
        'SaveOutput', 'on', 'SaveFormat', 'Array', 'ReturnWorkspaceOutputs', 'on');
    out = sim(model);
    data = [out.tout(:), out.yout];
    file_id = fopen(fullfile(output_folder, ['simscape_multibody_' name '.csv']), 'w');
    fprintf(file_id, '%s\n', header);
    format = [repmat('%.17e,', 1, size(data, 2) - 1) '%.17e\n'];
    fprintf(file_id, format, data');
    fclose(file_id);
    close_system(model, 0);
end
end

function [model, header] = build_case(name)
model = ['nuri_multibody_' name];
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
load_system('sm_lib');
load_system('nesl_utility');
world = add_world(model, [0 -9.80665 0]);
output_count = 0;
if strcmp(name, 'MB4')
    % 3D 이중 진자: 막대 1 m x 0.1 m x 0.05 m, 밀도 1000 kg/m^3.
    shoulder = add_revolute(model, 'shoulder', world, 0.7, 'High', 0, 'High');
    add_link(model, 'upper', shoulder.F, 1.0);
    upper_end = add_transform(model, 'upper_end', shoulder.F, [1 0 0], [1 0 0], 60);
    elbow = add_revolute(model, 'elbow', upper_end, -0.4, 'High', 0, 'High');
    add_link(model, 'lower', elbow.F, 1.0);
    output_count = add_sensor_outputs(model, shoulder, output_count);
    output_count = add_sensor_outputs(model, elbow, output_count);
    header = 't_s,shoulder_q,shoulder_w,elbow_q,elbow_w';
elseif strcmp(name, 'MB5')
    % 4절 링크: 바닥 4 m, 크랭크 1 m, 커플러 3 m, 로커 3.5 m. 단면 0.1 m x 0.05 m.
    % 낮은 우선순위 처음값은 Nuri 조립 결과 (같은 가지)다.
    crank = add_revolute(model, 'A', world, pi / 3, 'High', 2.0, 'High');
    add_link(model, 'crank', crank.F, 1.0);
    crank_end = add_transform(model, 'crank_end', crank.F, [1 0 0], [0 0 1], 0);
    coupler = add_revolute(model, 'B', crank_end, -0.18648, 'Low', 0, 'None');
    add_link(model, 'coupler', coupler.F, 3.0);
    coupler_end = add_transform(model, 'coupler_end', coupler.F, [3 0 0], [0 0 1], 0);
    pivot = add_transform(model, 'rocker_pivot', world, [4 0 0], [0 0 1], 0);
    rocker = add_revolute(model, 'D', pivot, 2.02771, 'Low', 0, 'None');
    add_link(model, 'rocker', rocker.F, 3.5);
    rocker_end = add_transform(model, 'rocker_end', rocker.F, [3.5 0 0], [0 0 1], 0);
    closing = add_revolute(model, 'C', coupler_end, 0, 'None', 0, 'None', false);
    link(model, closing.F, rocker_end);
    output_count = add_sensor_outputs(model, crank, output_count);
    output_count = add_sensor_outputs(model, coupler, output_count);
    output_count = add_sensor_outputs(model, rocker, output_count);
    header = 't_s,A_q,A_w,B_q,B_w,D_q,D_w';
else
    error('unknown case %s', name);
end
end

function show_dialog_parameters(block_path)
% 블록의 실제 대화 상자 매개변수 이름을 출력한다 (매개변수 이름 확인용).
disp(fieldnames(get_param(block_path, 'DialogParameters')));
end

function h = ports(model, name)
h = get_param([model '/' name], 'PortHandles');
end

function link(model, a, b)
add_line(model, a, b, 'autorouting', 'on');
end

function world = add_world(model, gravity)
add_block('sm_lib/Frames and Transforms/World Frame', [model '/World']);
add_block('sm_lib/Utilities/Mechanism Configuration', [model '/Mechanism Configuration'], ...
    'GravityVector', mat2str(gravity));
add_block('nesl_utility/Solver Configuration', [model '/Solver Configuration']);
world = ports(model, 'World').RConn(1);
link(model, ports(model, 'Mechanism Configuration').RConn(1), world);
link(model, ports(model, 'Solver Configuration').RConn(1), world);
end

function frame = add_transform(model, name, base, translation, axis, angle_deg)
% Rigid Transform: B -> F. 회전은 임의 축 둘레 angle_deg [deg], 이동은 직교 좌표 [m].
parameters = {'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(translation)};
if angle_deg ~= 0
    parameters = [parameters, {'RotationMethod', 'ArbitraryAxis', 'RotationArbitraryAxis', mat2str(axis), ...
        'RotationAngle', num2str(angle_deg, 17)}];
end
add_block('sm_lib/Frames and Transforms/Rigid Transform', [model '/' name], parameters{:});
h = ports(model, name);
link(model, base, h.LConn(1));
frame = h.RConn(1);
end

function joint = add_revolute(model, name, base, angle_rad, angle_priority, rate_rad_s, rate_priority, sense)
% Revolute Joint: B = LConn(1), F = RConn(1). 센서 q, w는 RConn(2), RConn(3)이다 (PC에서 확인).
if nargin < 8
    sense = true;
end
if sense
    parameters = {'SensePosition', 'on', 'SenseVelocity', 'on'};
else
    parameters = {};
end
if ~strcmp(angle_priority, 'None')
    parameters = [parameters, {'PositionTargetSpecify', 'on', 'PositionTargetPriority', angle_priority, ...
        'PositionTargetValue', num2str(angle_rad, 17), 'PositionTargetValueUnits', 'rad'}];
end
if ~strcmp(rate_priority, 'None')
    parameters = [parameters, {'VelocityTargetSpecify', 'on', 'VelocityTargetPriority', rate_priority, ...
        'VelocityTargetValue', num2str(rate_rad_s, 17), 'VelocityTargetValueUnits', 'rad/s'}];
end
add_block('sm_lib/Joints/Revolute Joint', [model '/' name], parameters{:});
h = ports(model, name);
link(model, base, h.LConn(1));
if sense
    joint = struct('name', name, 'F', h.RConn(1), 'q', h.RConn(2), 'w', h.RConn(3));
else
    joint = struct('name', name, 'F', h.RConn(1), 'q', [], 'w', []);
end
end

function add_link(model, name, frame, length_m)
% 프레임의 +x 방향 막대: 중심까지 length_m/2 이동한 뒤 Brick Solid (밀도 1000 kg/m^3).
center = add_transform(model, [name '_center'], frame, [length_m / 2 0 0], [0 0 1], 0);
add_block('sm_lib/Body Elements/Brick Solid', [model '/' name], ...
    'BrickDimensions', mat2str([length_m 0.1 0.05]), 'InertiaType', 'CalculateFromGeometry', ...
    'BasedOnType', 'Density', 'Density', '1000');
% Brick Solid의 프레임 포트 R의 위치 (LConn 또는 RConn)는 PC에서 확인한다.
solid_ports = ports(model, name);
link(model, center, [solid_ports.LConn solid_ports.RConn]);
end

function count = add_sensor_outputs(model, joint, count)
count = add_output(model, joint.q, count);
count = add_output(model, joint.w, count);
end

function count = add_output(model, port, count)
count = count + 1;
converter = ['out' num2str(count) '_ps'];
add_block('nesl_utility/PS-Simulink Converter', [model '/' converter]);
link(model, port, ports(model, converter).LConn(1));
add_block('simulink/Sinks/Out1', [model '/out' num2str(count)], 'Port', num2str(count));
link(model, ports(model, converter).Outport(1), ports(model, ['out' num2str(count)]).Inport(1));
end
