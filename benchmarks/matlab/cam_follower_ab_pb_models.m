function model = cam_follower_ab_pb_models(name)
% 작업 057f: Cam and Follower (AB-PB) 시험 모델 C1, C2의 매개변수와 Simscape 블록 목록.
% 절점 'r0' = Rotational World (AB), 't0' = Translational World (PB). 다른 절점 이름은 r (회전), t (병진)로 시작한다.
% 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍), ports (변 이름과 절점 이름의 쌍 목록),
%   input (입력 신호 번호 또는 0, 위쪽 포트), outputs (센서 출력 번호 목록, 아래쪽 포트를 왼쪽부터).
% PB 스프링의 rest_length는 시작 목표를 가진 변수다. 목표가 None이면 Simscape가 시작 때 바꾸므로 언제나 High로 둔다.
% 캠 포트 (R2026a, 위치로 확인): 왼쪽 Br, 오른쪽 Fr, 아래쪽 Bt, 위쪽 Ft.
% 축의 시작 각은 Initial Relative Angle (AB)의 High 목표 theta0로 고정한다 (없으면 Simscape가 시작 각을 임의로 고른다).
% 축의 회전은 Angular Velocity Actuator (AB)로 정한다. 그래서 Simscape 캠 토크의 부호가 운동에 영향을 주지 않는다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> ω(t) = A sin(2π f t + φ) + b [rad/s]. PS Sine Wave로 넣는다.

TE = 'Translational/Elements/';
TN = 'Translational/Sensors/';
RS = 'Rotational/Sources/';
RN = 'Rotational/Sensors/';
RE = 'Rotational/Elements/';
CAM = 'Mechanisms/Cam and Follower (AB-PB)';
high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
absolute = {'reference', 'foundation.enum.MeasurementReference.absolute'};
vector = @(values) ['[' strjoin(arrayfun(@(v) num2str(v, 17), values, 'UniformOutput', false), ' ') ']'];
model.name = name;
model.n_out = 201;
switch name
    case 'C1'
        % 기본 표: θ_i = linspace(0, 0.98·2π, 50), L_i = 0.25 + 0.1 sin θ_i. 종동절 → 스프링 → 질량.
        model.t_end = 4;
        model.angles = linspace(0, 0.98 * 2 * pi, 50);
        model.lengths = 0.25 + 0.1 * sin(model.angles);
        model.eccentricity = 0;
        model.p = struct('theta0', 0, 'k1', 200, 'rest1', 0.05, 'm', 0.2, 'k2', 100, 'rest2', 0.2, 'b', 0.5);
        p = model.p;
        model.inputs = [2 3 0.5 0];
        model.blocks = {
            struct('lib', [RS 'Angular Velocity Actuator (AB)'], 'params', {{}}, 'ports', {{'left', 'r0'; 'right', 'r1'}}, 'input', 1, 'outputs', [])
            struct('lib', [RE 'Initial Relative Angle (AB)'], 'params', {high('theta_rel', p.theta0)}, 'ports', {{'left', 'r0'; 'right', 'r1'}}, 'input', 0, 'outputs', [])
            struct('lib', CAM, 'params', {{'theta_TLU', vector(model.angles), 'length_TLU', vector(model.lengths), 'eccentricity', num2str(model.eccentricity, 17), 'force_check', 'simscape.enum.assert.action.none'}}, ...
                'ports', {{'left', 'r1'; 'right', 'r9'; 'bottom', 't0'; 'top', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k1, 17)}, high('rest_length', p.rest1), high('length', p.rest1)]}, 'ports', {{'left', 't1'; 'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Mass (PB)'], 'params', {[{'mass', num2str(p.m, 17)}, high('v', 0)]}, 'ports', {{'left', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k2, 17)}, high('rest_length', p.rest2)]}, 'ports', {{'left', 't0'; 'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b, 17)}}, 'ports', {{'left', 't0'; 'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TN 'Translational Motion Sensor (PB)'], 'params', {[absolute, {'velocity_port', 'false'}]}, 'ports', {{'right', 't1'}}, 'input', 0, 'outputs', 1)
            struct('lib', [TN 'Translational Motion Sensor (PB)'], 'params', {absolute}, 'ports', {{'right', 't2'}}, 'input', 0, 'outputs', [2 3])
            };
        model.output_names = {'x1', 'v2', 'x2'};
    case 'C2'
        % 고르지 않은 표, 편심 0.01, 음의 회전으로 2π 감기를 지난다, Fr 구동, 종동절 → 스프링과 감쇠기 (질량 없음), Bt는 World.
        model.t_end = 3;
        model.angles = [0 0.9 1.5 2.4 3.0 3.9 4.6 5.2 5.9];
        model.lengths = 0.1 + 0.03 * cos(model.angles) + 0.01 * sin(2 * model.angles);
        model.eccentricity = 0.01;
        model.p = struct('theta0', 0.4, 'k', 50, 'rest', 0.08, 'b', 2);
        p = model.p;
        model.inputs = [1.5 -2 0.8 0.3];
        model.blocks = {
            struct('lib', [RS 'Angular Velocity Actuator (AB)'], 'params', {{}}, 'ports', {{'left', 'r0'; 'right', 'r1'}}, 'input', 1, 'outputs', [])
            struct('lib', [RE 'Initial Relative Angle (AB)'], 'params', {high('theta_rel', p.theta0)}, 'ports', {{'left', 'r0'; 'right', 'r1'}}, 'input', 0, 'outputs', [])
            struct('lib', CAM, 'params', {{'theta_TLU', vector(model.angles), 'length_TLU', vector(model.lengths), 'eccentricity', num2str(model.eccentricity, 17), 'force_check', 'simscape.enum.assert.action.none'}}, ...
                'ports', {{'left', 'r9'; 'right', 'r1'; 'bottom', 't0'; 'top', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [TN 'Force Sensor (PB)'], 'params', {{}}, 'ports', {{'left', 't1'; 'right', 't2'}}, 'input', 0, 'outputs', 2)
            struct('lib', [TE 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k, 17)}, high('rest_length', p.rest)]}, 'ports', {{'left', 't0'; 'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b, 17)}}, 'ports', {{'left', 't0'; 'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TN 'Translational Motion Sensor (PB)'], 'params', {absolute}, 'ports', {{'right', 't1'}}, 'input', 0, 'outputs', [3 1])
            struct('lib', [RN 'Rotational Motion Sensor (AB)'], 'params', {[absolute, {'velocity_port', 'false'}]}, 'ports', {{'right', 'r1'}}, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'x1', 'force', 'v1', 'theta1'};
    otherwise
        error('unknown model %s', name);
end
end
