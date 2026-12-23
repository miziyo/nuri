function result = simscape_lib_driveline_transmissions(output_folder, selected, tolerance_factor)
% 작업 174 (정확도 감사 5차 ③): benchmarks/lib_driveline/bench_transmissions.jl의 변속기 7종을 Simscape Driveline 변속기 틀로 풀고
% 동적 응답 [ω_F, θ_F, ω_B, θ_B]를 기록한다. 사용법은 simscape_lib_driveline_vehicles.m과 같다.
%
% 회로는 bench_transmissions.jl과 같다: 입력 토크 1 N·m, 입력 관성 0.1 kg·m², 출력 관성 1 kg·m², 두 축 감쇠 0.05 N·m·s/rad.
% 기어 신호는 t = 0.1 s에 0에서 시험 기어로 바뀐다. 변속기 매개변수는 모두 기본값이다.
% 과도 응답을 보려고 끝 시각을 20 s에서 5 s로 줄이고 0.05 s마다 기록한다.
%
% 사례 이름: T<표 번호>_g<기어>, 후진은 gR.
% 포트 (R2026a): Inport 1 = 기어 G (Simulink 신호), LConn 1 = B, RConn 1 = F.

T = simscape_record_tools();
prefix = 'simscape_lib_driveline_transmissions_';
names = {'T1_g1', 'T1_g6', 'T1_g10', 'T1_gR', 'T2_g1', 'T2_g2', 'T2_g3', 'T2_g4', 'T2_gR', 'T3_g1', 'T3_g4', 'T3_gR', ...
    'T4_g1', 'T4_g6', 'T4_gR', 'T5_g1', 'T5_g7', 'T5_gR', 'T6_g1', 'T6_g8', 'T6_gR', 'T7_g1', 'T7_g2', 'T7_g5', 'T7_g9', 'T7_gR'};
arguments = {[], [], []};
if nargin >= 1, arguments{1} = output_folder; end
if nargin >= 2, arguments{2} = selected; end
if nargin >= 3, arguments{3} = tolerance_factor; end
build = @(name) build_case(T, name);
if nargout > 0
    result = T.model(prefix, char(selected), build, 1);
    return
end
T.run(prefix, names, build, arguments{:});
end

function case_data = build_case(T, name)
paths = {'10-Speed', '4-Speed CR-CR', '4-Speed Ravigneaux', '6-Speed Lepelletier', '7-Speed Lepelletier', '8-Speed', '9-Speed'};
gear = -1;
if name(end) ~= 'R'
    gear = str2double(name(5:end));
end
F = 'fl_lib/Mechanical/';
load_system('sdl_lib');
sensor = [F 'Mechanical Sensors/Ideal Rotational Motion Sensor'];
damper = [F 'Rotational Elements/Rotational Damper'];
blocks = {
    {'SensorF', sensor, {}, {'L1', 'f', 'R1', 'rground', 'R2', 'y1@rad/s', 'R3', 'y2@rad'}}
    {'SensorB', sensor, {}, {'L1', 'b', 'R1', 'rground', 'R2', 'y3@rad/s', 'R3', 'y4@rad'}}
    T.constant_signal('Command', 'u', 1)
    {'Torque', [F 'Mechanical Sources/Ideal Torque Source'], {}, {'L1', 'b', 'R1', 'u', 'R2', 'rground'}}
    {'InertiaB', [F 'Rotational Elements/Inertia'], {'inertia', '0.1'}, {'L1', 'b'}}
    {'LossB', damper, {'D', '0.05'}, {'L1', 'b', 'R1', 'rground'}}
    {'Transmission', ['sdl_lib/Transmissions/' paths{str2double(name(2))}], {}, {'L1', 'b', 'R1', 'f'}}
    {'InertiaF', [F 'Rotational Elements/Inertia'], {'inertia', '1'}, {'L1', 'f'}}
    {'LossF', damper, {'D', '0.05'}, {'L1', 'f', 'R1', 'rground'}}
    {'Wall', [F 'Rotational Elements/Mechanical Rotational Reference'], {}, {'L1', 'rground'}}
    };
case_data = struct('blocks', {blocks}, 'stop_s', 5, 'steps', 100, 'prepare', @(model) add_gear(model, gear));
end

function add_gear(model, gear)
add_block('simulink/Sources/Step', [model '/Gear'], 'Time', '0.1', 'Before', '0', 'After', num2str(gear));
add_line(model, 'Gear/1', 'Transmission/1');
end
