function model = wheel_axle_ab_pb_models(name)
% 작업 057e: Wheel and Axle (AB-PB) 시험 모델 W1, W2의 매개변수와 Simscape 블록 목록.
% 절점 'r0' = Rotational World (AB), 't0' = Translational World (PB). 다른 절점 이름은 r (회전), t (병진)로 시작한다.
% 블록 항목: lib (fl_lib 아래 경로), params (이름, 값 쌍), ports (변 이름과 절점 이름의 쌍 목록),
%   input (입력 신호 번호 또는 0, 위쪽 포트), outputs (센서 출력 번호 목록, 아래쪽 포트를 왼쪽부터).
% 변 이름: left, right, top. 같은 변에 포트가 여럿이면 위에서 아래 (왼쪽에서 오른쪽) 순서다.
% 입력 신호 k: inputs(k, :) = [A b f φ] -> τ(t) = A sin(2π f t + φ) + b [N·m]. PS Sine Wave로 넣는다.
% 시작값은 관성의 각속도와 스프링 길이·각을 High 목표로 고정한다. 질량 속도는 바퀴 식이 정하므로 목표를 두지 않는다.

RE = 'Rotational/Elements/';
RS = 'Rotational/Sources/';
RN = 'Rotational/Sensors/';
TE = 'Translational/Elements/';
TN = 'Translational/Sensors/';
TU = 'Translational/Utilities/';
MW = 'Mechanisms/Wheel and Axle (AB-PB)';
high = @(variable, value) {[variable '_specify'], 'on', [variable '_priority'], 'High', variable, num2str(value, 17)};
absolute = {'reference', 'foundation.enum.MeasurementReference.absolute'};
model.name = name;
model.n_out = 201;
switch name
    case 'W1'
        model.t_end = 3;
        model.p = struct('J', 0.02, 'R', 0.05, 'orientation', 1, 'b_r', 0.01, 'm', 2, 'g', 9.81, 'beta_deg', 90, 'b_t', 5);
        p = model.p;
        model.inputs = [0.5 1.2 0.5 0];
        model.blocks = {
            struct('lib', [RS 'Torque Actuator (AB)'], 'params', {{}}, 'ports', {{'left', 'r0'; 'right', 'r1'}}, 'input', 1, 'outputs', [])
            struct('lib', [RE 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J, 17)}, high('w', 0)]}, 'ports', {{'left', 'r1'; 'right', 'r9'}}, 'input', 0, 'outputs', [])
            struct('lib', MW, 'params', {{'R', num2str(p.R, 17), 'or', 'foundation.enum.WheelOrientation.Positive'}}, 'ports', {{'left', 'r1'; 'right', 'r2'; 'top', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [RE 'Rotational Damper (AB)'], 'params', {{'damping', num2str(p.b_r, 17)}}, 'ports', {{'left', 'r2'; 'right', 'r0'}}, 'input', 0, 'outputs', [])
            struct('lib', [TN 'Force Sensor (PB)'], 'params', {{}}, 'ports', {{'left', 't1'; 'right', 't2'}}, 'input', 0, 'outputs', 3)
            struct('lib', [TE 'Mass (PB)'], 'params', {{'mass', num2str(p.m, 17)}}, 'ports', {{'left', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TU 'Mechanical Translational Properties (PB)'], 'params', {{'gravity', num2str(p.g, 17), 'beta', num2str(p.beta_deg, 17), 'beta_unit', 'deg'}}, 'ports', {{'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b_t, 17)}}, 'ports', {{'left', 't0'; 'right', 't2'}}, 'input', 0, 'outputs', [])
            struct('lib', [RN 'Rotational Motion Sensor (AB)'], 'params', {absolute}, 'ports', {{'right', 'r1'}}, 'input', 0, 'outputs', [1 2])
            struct('lib', [TN 'Translational Motion Sensor (PB)'], 'params', {[absolute, {'position_port', 'false'}]}, 'ports', {{'right', 't2'}}, 'input', 0, 'outputs', 4)
            };
        model.output_names = {'w1', 'theta1', 'force', 'v2'};
    case 'W2'
        model.t_end = 2;
        model.p = struct('J', 0.005, 'R', 0.1, 'orientation', -1, 'k_r', 2, 'theta0', 0.1, 'm', 0.5, 'k_t', 200, ...
            'rest', 0.05, 'x0', 0.08, 'b_t', 1);
        p = model.p;
        model.inputs = [0.2 0 1.5 0.4];
        model.blocks = {
            struct('lib', [RS 'Torque Actuator (AB)'], 'params', {{}}, 'ports', {{'left', 'r0'; 'right', 'r2'}}, 'input', 1, 'outputs', [])
            struct('lib', [RE 'Inertia (AB)'], 'params', {[{'inertia', num2str(p.J, 17)}, high('w', 0)]}, 'ports', {{'left', 'r2'; 'right', 'r9'}}, 'input', 0, 'outputs', [])
            struct('lib', MW, 'params', {{'R', num2str(p.R, 17), 'or', 'foundation.enum.WheelOrientation.Negative'}}, 'ports', {{'left', 'r1'; 'right', 'r2'; 'top', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [RE 'Rotational Spring (AB)'], 'params', {[{'stiffness', num2str(p.k_r, 17)}, high('theta_rel', p.theta0), high('theta_rel_unloaded', 0)]}, 'ports', {{'left', 'r0'; 'right', 'r1'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Mass (PB)'], 'params', {{'mass', num2str(p.m, 17)}}, 'ports', {{'left', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Spring (PB)'], 'params', {[{'stiffness', num2str(p.k_t, 17)}, high('rest_length', p.rest), high('length', p.x0)]}, 'ports', {{'left', 't0'; 'right', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [TE 'Translational Damper (PB)'], 'params', {{'damping', num2str(p.b_t, 17)}}, 'ports', {{'left', 't0'; 'right', 't1'}}, 'input', 0, 'outputs', [])
            struct('lib', [RN 'Rotational Motion Sensor (AB)'], 'params', {[absolute, {'velocity_port', 'false'}]}, 'ports', {{'right', 'r1'}}, 'input', 0, 'outputs', 1)
            struct('lib', [TN 'Translational Motion Sensor (PB)'], 'params', {absolute}, 'ports', {{'right', 't1'}}, 'input', 0, 'outputs', [2 3])
            };
        model.output_names = {'theta1', 'v1', 'x1'};
    otherwise
        error('unknown model %s', name);
end
end
